/**
 * Hunter Adams (vha3@cornell.edu)
 * 
 * This demonstration animates two balls bouncing about the screen.
 * Through a serial interface, the user can change the ball color.
 *
 * HARDWARE CONNECTIONS
  - GPIO 16 ---> VGA Hsync
  - GPIO 17 ---> VGA Vsync
  - GPIO 18 ---> VGA Green lo-bit --> 470 ohm resistor --> VGA_Green
  - GPIO 19 ---> VGA Green hi_bit --> 330 ohm resistor --> VGA_Green
  - GPIO 20 ---> 330 ohm resistor ---> VGA-Blue
  - GPIO 21 ---> 330 ohm resistor ---> VGA-Red
  - RP2040 GND ---> VGA-GND
 *
 * RESOURCES USED
 *  - PIO state machines 0, 1, and 2 on PIO instance 0
 *  - DMA channels (2, by claim mechanism)
 *  - 153.6 kBytes of RAM (for pixel color data)
 *
 */

// Include the VGA grahics library
#include "vga16_graphics_v2.h"
// Include standard libraries
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
// Include Pico libraries
#include "pico/stdlib.h"
#include "pico/divider.h"
#include "pico/multicore.h"
// Include hardware libraries
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/spi.h"
#include "hardware/clocks.h"
#include "hardware/pll.h"
// Include protothreads
#include "pt_cornell_rp2040_v1_4.h"
// Include ADC
#include "hardware/adc.h"

/////////////////////////// fixed point macros ////////////////////////////////
typedef signed int fix15 ;
#define multfix15(a,b) ((fix15)((((signed long long)(a))*((signed long long)(b)))>>15))
#define float2fix15(a) ((fix15)((a)*32768.0)) // 2^15
#define fix2float15(a) ((float)(a)/32768.0)
#define absfix15(a) abs(a) 
#define int2fix15(a) ((fix15)(a << 15))
#define fix2int15(a) ((int)(a >> 15))
#define char2fix15(a) (fix15)(((fix15)(a)) << 15)
#define divfix(a,b) (fix15)(div_s64s64( (((signed long long)(a)) << 15), ((signed long long)(b))))
/////////////////////////// fixed point macros ////////////////////////////////



/////////////////////////// Audio Generation ////////////////////////////////

#define sine_table_size 256

// Sine table
int raw_sin[sine_table_size] ;

// Table of values to be sent to DAC
unsigned short DAC_data[sine_table_size] ;

// Pointer to the address of the DAC data table
unsigned short * address_pointer_dma = &DAC_data[0] ;

// A-channel, 1x, active
#define DAC_config_chan_A 0b0011000000000000

//SPI configurations
#define PIN_MISO 4
#define PIN_CS   5
#define PIN_SCK  6
#define PIN_MOSI 7
#define SPI_PORT spi0

///
// ===== Simple bottom histogram (15 bins) =====
// uses your VGA primitives: clearRect, fillRect, drawHLine, drawVLine

#include <stdint.h>

// Number of DMA transfers per event
const uint32_t transfer_count = sine_table_size ;

// DMA channel variables
int data_chan;
int ctrl_chan;

/////////////////////////// Audio Generation ////////////////////////////////



/////////////////////////// Ball Things ////////////////////////////////

// Wall detection
#define hitBottom(b) (b>int2fix15(338)) // bottom of the last peg
#define hitTop(b) (b<int2fix15(0))
#define hitLeft(a) (a<int2fix15(0))
#define hitRight(a) (a>int2fix15(640))

// uS per frame
#define FRAME_RATE 33000
int boot_time ;
int time_since_boot ;


// the color of the ball
char color = WHITE ;

// Ball structure
typedef struct { fix15 x, y, vx, vy; } Ball; // store position and velocity
#define MAX_BALLS 1048 
Ball balls[MAX_BALLS];


int numBallsCurr; //current number of balls / 2
int numBallsPrev; //previous number of balls / 2
int diff = 0; //difference between current and previous number of balls / 2
int ball_core_partition = MAX_BALLS*0.5; //partition index for core 0 and core 1 [.core 0..  |.core 2..  ]
int core_0_ball_range; // end of core 0's range in the balls array
int core_1_ball_range; // end of core 1's range in the balls array
int fallenBalls_0 = 0; // total number of fallen balls in core0
int fallenBalls_1 = 0; // total number of fallen balls in core1
int fallenBalls = 0; // fallenBalls_0 + fallenBalls_1 = total # fallen balls

// Physics parameters
fix15 bounciness = float2fix15(0.5);
fix15 gravity = float2fix15(0.75);

enum ControlState { STATE_IDLE, STATE_NUM_BALLS, STATE_BOUNCINESS }; // states to set the setting of the User Input
volatile enum ControlState current_state = STATE_IDLE; // start in idle 

 
/////////////////////////// Ball Things ////////////////////////////////


/////////////////////////// Peg Things ////////////////////////////////
// Peg parameters 
#define PEG_R    6
#define BALL_R   3
#define V_SEP    19
#define H_SEP    38
#define COMB_R   9
#define NUM_PEGS 136 
#define NUM_ROWS 16

// struct to store x and y positions of the pegs
typedef struct { int16_t x, y; } Peg;
Peg pegs[NUM_PEGS]; // array of all the pegs 

/////////////////////////// Peg Things ////////////////////////////////



/////////////////////////// ADC configuration ////////////////////////////////
// ADC Channel and pin
#define ADC_CHAN 0
#define ADC_PIN 26

// DMA channels for sampling ADC
int sample_chan ;
int control_chan ;
/////////////////////////// ADC configuration ////////////////////////////////



///////////////////////////// Histogram ////////////////////////////////

//SCREEN_W       640
//SCREEN_H       480
#define HIST_WIDTH     42
#define HIST_PAD       5
#define BIN_COUNT      15
#define PEG_BIN_INX    121
#define MAX_HEIGHT     120

int bin[BIN_COUNT] = {0}; // bins for histogram

// check which bin the ball fell through
void bin_increment(fix15 x_pos){
  int x = fix2int15(x_pos);
  int num_bin = 0;
  for (int i = PEG_BIN_INX ; i < NUM_PEGS ; i++){
      if ( x < pegs[i].x ){
        bin[num_bin]++;
        return;
      }
      num_bin++;
  }
}

// print the normalized histogram 
void print_hist(){
  int x_pos = 5;
  int y_pos = 0;
  int max_h = 0;
  for( int i = 0 ; i < BIN_COUNT ; i++) {
    if (bin[i] > max_h){
      max_h = bin[i];
    }
  }

  fillRect(0, 360, 640, MAX_HEIGHT, BLACK);
  //fix15 max_h_fix = int2fix15(max_h);

  for( int i = 0 ; i < BIN_COUNT ; i++) {
    //int height = fix2int15(divfix(multfix15(int2fix15(bin[i]), int2fix15(MAX_HEIGHT)), max_h_fix ));
    int height = (bin[i]*MAX_HEIGHT)/max_h;
    y_pos = 480 - height;
    fillRect(x_pos, y_pos, HIST_WIDTH, height, WHITE);
    x_pos += HIST_WIDTH;
  }

}

///////////////////////////// Histogram ////////////////////////////////



/////////////////////////// Functions ////////////////////////////////

// Create a peg
void spawnPeg(int index) {
    fillCircle(pegs[index].x, pegs[index].y, PEG_R, WHITE);
}

// Create all pegs
void spawnAllPegs() {
    for (int i = 0; i < NUM_PEGS; i++) {
        fillCircle(pegs[i].x, pegs[i].y, PEG_R, WHITE);
    }
}

// precompute the location of the pegs
/////////Generated Code/////////
void calcPegLocations(int N) {
    int start_x = 320; // Arena horizontal center
    int start_y = 50; // Top row Y-position
    int k = 0;
    for (int row = 0; row < N; row++) {
        int pegs_in_row = row + 1;
        // Calculate starting X for this row (centered horizontally)
        int row_width = (pegs_in_row - 1) * H_SEP;
        int row_start_x = start_x - (row_width * 0.5);
        int y = start_y + row * V_SEP;

        for (int i = 0; i < pegs_in_row; i++) {
            int x = row_start_x + i * H_SEP;
            pegs[k].x = x;
            pegs[k].y = y;
            k++;
        }
    }
}
/////////Generated Code/////////

// Create a ball
void spawnBall(fix15* x, fix15* y, fix15* vx, fix15* vy)
{
  // Start in center of screen
  *x = int2fix15(320) ;
  *y = int2fix15(0) ;

   // Random x velocity between 0 and 1
  *vx = ((fix15)(rand() & 0xFFFF) ) - int2fix15(1);
  
  // Start with 0 y velocity 
  *vy = int2fix15(0) ;
}

// Draw the boundaries
void drawArena() {
  drawVLine(100, 100, 280, WHITE) ;
  drawVLine(540, 100, 280, WHITE) ;
  drawHLine(100, 100, 440, WHITE) ;
  drawHLine(100, 380, 440, WHITE) ;
}

/////////////////////////// Functions ////////////////////////////////



/////////////////////////// Ball Physics ////////////////////////////////

// Detect wallstrikes, detect peg collision, update velocity and position
void wallsAndEdges(fix15* x, fix15* y, fix15* vx, fix15* vy, bool core_0)
{
  // Reverse direction if we've hit a wall
  if (hitTop(*y)) {
    *vy = (-*vy) ;
    *y  = (*y + int2fix15(5)) ;
  }
  if (hitBottom(*y)) { 
    //------------------------------------new--------------------------------------
    //update histogram and ball count
    bin_increment(*x) ;
    core_0 ? fallenBalls_0++ : fallenBalls_1++;

    //reset ball
    *vy = (int2fix15(0)) ;
    *vx = ((fix15)(rand() & 0xFFFF) ) - int2fix15(1);
    *y  = int2fix15(0) ;
    *x = int2fix15(320) ;

    //------------------------------------new--------------------------------------
  } 
  if (hitRight(*x)) {
    *vx = (-*vx) ;
    *x  = (*x - int2fix15(5)) ;
  }
  if (hitLeft(*x)) {
    *vx = (-*vx) ;
    *x  = (*x + int2fix15(5)) ;
  } 
  
  //------------------------------------new--------------------------------------
  for(int peg_n = 0; peg_n < NUM_PEGS; peg_n++) {
    fix15 dx = *x - int2fix15(pegs[peg_n].x) ;
    fix15 dy = *y - int2fix15(pegs[peg_n].y) ;
    if ((absfix15(dx) < (int2fix15(COMB_R))) && (absfix15(dy) < int2fix15(COMB_R))) {
      //possible collision

      // //alfa beta max approximaiton for sqrt 
      // generated code // <- alfa = 1 ; beta = 3/8 ; mean error = 4.25
      fix15 ax = absfix15(dx);
      fix15 ay = absfix15(dy);
      // order so max >= min
      fix15 maxv = (ax >= ay) ? ax : ay;
      fix15 minv = (ax >= ay) ? ay : ax;
      fix15 beta_min = (minv >> 1) - ((minv + (1 << 2)) >> 3);
      fix15 distance = maxv + beta_min;
      // generated code //
      
      fix15 normal_x = divfix(dx, distance) ;
      fix15 normal_y = divfix(dy, distance) ;
      fix15 intermediate_term = multfix15(int2fix15(-2), ((multfix15(normal_x, *vx)) + (multfix15(normal_y, *vy)))) ;
      if (intermediate_term > 0) { 
        // we have a collision
        *x = int2fix15(pegs[peg_n].x) + (multfix15(normal_x, (distance+1))) ; // pop the ball out of the peg
        *y = int2fix15(pegs[peg_n].y) + (multfix15(normal_y, (distance+1))) ; 
        *vx = *vx + (multfix15(normal_x, intermediate_term)) ;
        *vy = *vy + (multfix15(normal_y, intermediate_term)) ;

        // create sound
        dma_start_channel_mask(1u << ctrl_chan) ;
    
        // update x and y velocity
        *vx = multfix15(bounciness, *vx) ;
        *vy = multfix15(bounciness, *vy) ;
        break;
      }
    } 
  }
  // Apply gravity
  *vy = *vy + gravity ;
  //------------------------------------new--------------------------------------
  // Update position using velocity
  *x = *x + *vx ;
  *y = *y + *vy ;
}

/////////////////////////// Ball Physics ////////////////////////////////


// ==================================================
// === Update Balls + Update Distaplay Thread     ===
// ==================================================
static PT_THREAD (protothread_serial(struct pt *pt))
{
    PT_BEGIN(pt);
    // wait for 0.1 sec
    PT_YIELD_usec(1000000) ;
    // announce the threader version
    sprintf(pt_serial_out_buffer, "Protothreads RP2040 v1.0\n\r");
    // non-blocking write
    serial_write ;

      while(1) {
      if (current_state == STATE_NUM_BALLS) {
        numBallsPrev = numBallsCurr;
        numBallsCurr = adc_read() >> 3 ; //0-4000 
        diff = numBallsCurr - numBallsPrev;
      } else if (current_state == STATE_BOUNCINESS) {
        fix15 new_bounce = float2fix15((float)adc_read() / 4095.0); // Map to 0.0 - 1.0
        bounciness = new_bounce;
      }

      PT_YIELD_usec(500000) ; 

      } // END WHILE(1)
  PT_END(pt);
} 

// ==================================================
// === Update Balls + Update Distaplay Thread     ===
// ==================================================

// Animation on core 0
static PT_THREAD (protothread_anim(struct pt *pt))
{
    // Mark beginning of thread
    PT_BEGIN(pt);

    // Variables for maintaining frame rate
    static int begin_time ;
    static int spare_time ;

    // Spawn pegs
    spawnAllPegs() ;

    while(1) {
      // Measure time at start of thread
      begin_time = time_us_32() ; 
      
      // update number of animbated balls
      if(diff > 0) {
        // add balls
        for(int i = core_0_ball_range; i < numBallsCurr; i++) {
          spawnBall(&balls[i].x, &balls[i].y, &balls[i].vx, &balls[i].vy);
          fillCircle(fix2int15(balls[i].x), fix2int15(balls[i].y), BALL_R, BLACK);
        }
        core_0_ball_range = numBallsCurr; // update index for end of core0 range in ball array
      } else if (diff < 0){
        // remove balls
        for(int i = numBallsCurr; i < core_0_ball_range; i++) {
          fillCircle(fix2int15(balls[i].x), fix2int15(balls[i].y), BALL_R, BLACK);
        }
        core_0_ball_range = numBallsCurr; // update index for end of core0 range in ball array
      }

      // erase ball
      for (int i = 0; i < core_0_ball_range; i++) {
        fillCircle(fix2int15(balls[i].x), fix2int15(balls[i].y), BALL_R, BLACK); 
        
        wallsAndEdges(&balls[i].x, &balls[i].y, &balls[i].vx, &balls[i].vy, 0) ;// update boid's position and velocity
        
        // draw the ball at its new position
        fillCircle(fix2int15(balls[i].x), fix2int15(balls[i].y), BALL_R, color);
      }
      spawnAllPegs();

      // delay in accordance with frame rate
      spare_time = FRAME_RATE - (time_us_32() - begin_time) ;
      

      // yield for necessary amount of time
      PT_YIELD_usec(spare_time) ;
     // NEVER exit while
    } // END WHILE(1)
  PT_END(pt);
} // animation thread


// Animation on core 1
static PT_THREAD (protothread_anim1(struct pt *pt))
{
    // Mark beginning of thread
    PT_BEGIN(pt);

    // Variables for maintaining frame rate
    static int begin_time ;
    static int spare_time ;

    while(1) {
      // Measure time at start of thread
      begin_time = time_us_32() ;  
      
      
      // update number of animbated balls

      if(diff > 0) {
         // add balls
        int core_1_ball_range_new = ball_core_partition + numBallsCurr;
        for(int i = core_1_ball_range; i < core_1_ball_range_new; i++) {
          spawnBall(&balls[i].x, &balls[i].y, &balls[i].vx, &balls[i].vy);
          fillCircle(fix2int15(balls[i].x), fix2int15(balls[i].y), BALL_R, BLACK);
        }
        core_1_ball_range = core_1_ball_range_new; // update index for end of core1 range in ball array
      } else if (diff < 0){
        // remove balls
        int core_1_ball_range_new = ball_core_partition + numBallsCurr;
        for(int i = core_1_ball_range_new; i < core_1_ball_range; i++) {
          fillCircle(fix2int15(balls[i].x), fix2int15(balls[i].y), BALL_R, BLACK);
        }
        core_1_ball_range = core_1_ball_range_new;  // update index for end of core1 range in ball array
        //[   >     |    >    ]
      }
        
      // erase ball
      for (int i = ball_core_partition; i < core_1_ball_range; i++) {
        fillCircle(fix2int15(balls[i].x), fix2int15(balls[i].y), BALL_R, BLACK);
        wallsAndEdges(&balls[i].x, &balls[i].y, &balls[i].vx, &balls[i].vy, 1) ;// update boid's position and velocity
      // draw the ball at its new position
        fillCircle(fix2int15(balls[i].x), fix2int15(balls[i].y), BALL_R, color); 
      }

      
      spawnAllPegs();

      fallenBalls = fallenBalls_0 + fallenBalls_1; // total fallen balls

      // draw simulation information in top-left of VGA screen
      fillRect(10, 10, 200, 150, BLACK);
      setCursor(10, 10); 
      setTextColor(WHITE);
      setTextSize(1);
      writeString("Time since boot: ");
      char buf[32];
      snprintf(buf, sizeof buf, "%d", time_since_boot);
      writeString(buf);
      setCursor(10, 40);
      writeString("fallen balls: ");
      char buf2[32];
      snprintf(buf2, sizeof buf2, "%d", fallenBalls);
      writeString(buf2);
      setCursor(10, 70);
      writeString("balls being animated: ");
      char buf3[32];
      snprintf(buf3, sizeof buf3, "%d", numBallsCurr << 1);
      writeString(buf3);
      setCursor(10, 100);
      writeString("bounciness: ");
      char buf4[32];
      snprintf(buf4, sizeof buf3, "%f", fix2float15(bounciness));
      writeString(buf4);

      setCursor(10, 130);
      writeString("State: ");
      if (current_state == STATE_IDLE) writeString("Idle");
      else if (current_state == STATE_NUM_BALLS) writeString("Num Balls");
      else if (current_state == STATE_BOUNCINESS) writeString("Bounciness");


      // delay in accordance with frame rate
      spare_time = FRAME_RATE - (time_us_32() - begin_time) ;
      time_since_boot = time_us_32() - boot_time;
      // yield for necessary amount of time
      PT_YIELD_usec(spare_time) ;
     // NEVER exit while
    } // END WHILE(1)
  PT_END(pt);
} // animation thread

//print the histogram once per second
static PT_THREAD (protothread_histogram(struct pt *pt)){
    PT_BEGIN(pt);
    // wait for 0.1 sec
    PT_YIELD_usec(1000000) ;
    
    while(1) {
      print_hist();
      PT_YIELD_usec(1000000) ; // every 1 second
    }
  PT_END(pt);
} 

static PT_THREAD(protothread_button(struct pt *pt)) { // Button thread
    PT_BEGIN(pt);
    static int button_prev = 1;
    static int button_curr;

    while(1) {
        button_curr = gpio_get(15);

        if (button_prev == 1 && button_curr == 0) { // falling edge
            current_state = (current_state + 1) % 3; // cycle states
        }

        button_prev = button_curr;
        PT_YIELD_usec(100000); // 100ms debounce
    }

    PT_END(pt);
}



// ========================================
// === core 1 main -- started in main below
// ========================================
void core1_main(){
  // Add animation thread
  pt_add_thread(protothread_anim1);
  pt_add_thread(protothread_histogram);
  // Start the scheduler
  pt_schedule_start ;

}

// ========================================
// === main
// ========================================
// USE ONLY C-sdk library
int main(){
  set_sys_clock_khz(150000, true) ;
  // initialize stio
  stdio_init_all() ;
  gpio_init(11);
  gpio_set_dir(11, GPIO_IN);
  gpio_pull_up(11);

  boot_time = time_us_32() ; 
  /////////Generate Peg Locations/////////
  calcPegLocations(NUM_ROWS);
  for (int i = 0; i < MAX_BALLS; i++) {
          spawnBall(&balls[i].x, &balls[i].y, &balls[i].vx, &balls[i].vy);
          fillCircle(fix2int15(balls[i].x), fix2int15(balls[i].y), BALL_R, BLACK);
  }
  /////////Generate Peg Locations/////////

  /////////DMA/////////

  // Initialize SPI channel (channel, baud rate set to 20MHz)
    spi_init(SPI_PORT, 20000000) ;

  // Format SPI channel (channel, data bits per transfer, polarity, phase, order)
    spi_set_format(SPI_PORT, 16, 0, 0, 0);

    // Map SPI signals to GPIO ports, acts like framed SPI with this CS mapping
    gpio_set_function(PIN_MISO, GPIO_FUNC_SPI);
    gpio_set_function(PIN_CS, GPIO_FUNC_SPI) ;
    gpio_set_function(PIN_SCK, GPIO_FUNC_SPI);
    gpio_set_function(PIN_MOSI, GPIO_FUNC_SPI);

    // Build sine table and DAC data table
    int i ;
    for (i=0; i<(sine_table_size); i++){
        raw_sin[i] = (int)(2047 * sin((float)i*6.283/(float)sine_table_size) + 2047); //12 bit
        DAC_data[i] = DAC_config_chan_A | (raw_sin[i] & 0x0fff) ;
    }

    // Select DMA channels
    int data_chan = dma_claim_unused_channel(true);;
    int ctrl_chan = dma_claim_unused_channel(true);;

    // Setup the control channel
    dma_channel_config c = dma_channel_get_default_config(ctrl_chan);   // default configs
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);             // 32-bit txfers
    channel_config_set_read_increment(&c, false);                       // no read incrementing
    channel_config_set_write_increment(&c, false);                      // no write incrementing
    //channel_config_set_chain_to(&c, data_chan);                         // chain to data channel

    dma_channel_configure(
        ctrl_chan,                          // Channel to be configured
        &c,                                 // The configuration we just created
        &dma_hw->ch[data_chan].read_addr,   // Write address (data channel read address)
        &address_pointer_dma,                   // Read address (POINTER TO AN ADDRESS)
        1,                                  // Number of transfers
        false                               // Don't start immediately
    );

    // Setup the data channel
    dma_channel_config c2 = dma_channel_get_default_config(data_chan);  // Default configs
    channel_config_set_transfer_data_size(&c2, DMA_SIZE_16);            // 16-bit txfers
    channel_config_set_read_increment(&c2, true);                       // yes read incrementing
    channel_config_set_write_increment(&c2, false);                     // no write incrementing
    // (X/Y)*sys_clk, where X is the first 16 bytes and Y is the second
    // sys_clk is 125 MHz unless changed in code. Configured to ~44 kHz
    dma_timer_set_fraction(0, 0x0017, 0xffff) ;
    // 0x3b means timer0 (see SDK manual)
    channel_config_set_dreq(&c2, 0x3b);                                 // DREQ paced by timer 0
    // chain to the controller DMA channel
    channel_config_set_chain_to(&c2, ctrl_chan);                        // Chain to control channel


    dma_channel_configure(
        data_chan,                  // Channel to be configured
        &c2,                        // The configuration we just created
        &spi_get_hw(SPI_PORT)->dr,  // write address (SPI data register)
        DAC_data,                   // The initial read address
        sine_table_size,            // Number of transfers
        false                       // Don't start immediately.
    );

  /////////DMA/////////

  // initialize ADC
  adc_init();
  adc_gpio_init(ADC_PIN);
  adc_select_input(ADC_CHAN) ;
  numBallsPrev = 0;
  numBallsCurr = 0b111111111; //1024 
  core_0_ball_range = numBallsCurr;
  core_1_ball_range = ball_core_partition + core_0_ball_range;

  // initialize VGA
  initVGA() ;

  // start core 1 
  multicore_reset_core1();
  multicore_launch_core1(&core1_main);

  // add threads
  pt_add_thread(protothread_serial);
  pt_add_thread(protothread_anim);
  pt_add_thread(protothread_button);

  // start scheduler
  pt_schedule_start ;
}