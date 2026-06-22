/*
|=============================================================
|   DIB.H   -   Defines for DIB
|
|=============================================================
*/

#define TRUE         1
#define FALSE        0

// Board Specific Options
#define  DIB    1   // Original Device Interface Board (generic)
#define  SIB    2   // Simulator Interface Board (used in Simulator)
#define  RSM    3   // Remote Safety Board (Table Module)

#define  BOARD   RSM


#if (BOARD == SIB)
  #define App_Version_Name   "SimIf_App"
  #define USE_CAN   1
#elif (BOARD == DIB)
  #define App_Version_Name   "DevIf_App"
  #define USE_CAN   0
#elif (BOARD == RSM)
  #define App_Version_Name   "RsmIf_App"
  #define USE_CAN   1
#else   // oops!
  #define App_Version_Name   "???If_App"
  #define USE_CAN   0
#endif


/*  Version numbers follow form of:  x.yy
 |      x = major version:  0..9
 |      y = minor version: 00..99
 */

#define App_Version_Major     0
#define App_Version_Minor     6   /* Ver 0.06  */
#define App_Version_Year     11   /* base year 2000 */
#define App_Version_Month     3   /* Mar */
#define App_Version_Day       4

#define LED_ON_TIME       30  //number of 10ms ticks (300ms)
#define LED_OFF_TIME      20  //number of 10ms ticks (200ms)

// *** Common Defines **
#if !defined(BYTE_DEF)
  typedef unsigned char BYTE;
  typedef unsigned int WORD;
  typedef unsigned long;
  #define BYTE_DEF
#endif

#if !defined(min)
  #define MAX(a,b) (((a) > (b)) ? (a) : (b))
  #define MIN(a,b) (((a) < (b)) ? (a) : (b))
  #define RANGE_LMT(a, l, h) (((a) > (h)) ? (h) : (((a) < (l)) ? (l) : (a)))
  /* note: this macro allows clean BYTE to WORD conversions (without hassles with sign extension */
  #define BTOW(msb, lsb)((((msb)&0xFF)<<8) | ((lsb)&0xFF))
#endif


#if !defined(LOWBYTE)
  #define LOWBYTE(word)   ((BYTE)( (word)&0xFF) )
  #define HIGHBYTE(word)  (LOWBYTE( (word)>>8 ) )
  #define DIM(x)          (sizeof(x) / sizeof(x[0]))
#endif

//-----------------------------------------------------------------------------
// Global CONSTANTS
//-----------------------------------------------------------------------------


//
//  Flash Memory Map:
//       0xFC00-FFFF reserved for SiLabs
//       0xFA00-FBFF reserved for flash lock byte
//       0xF800-F9FF NV application Data storage
//       0x1000-F7FF Application Code
//           0xF7FF = App CRC MSB
//           0xF7FE = App CRC LSB
//       0x0000-0FFF Boot Loader
//           0x0FFF = Boot Loader CRC MSB
//           0x0FFE = Boot Loader CRC LSB
//           0x0FFD = Boot Loader Version Major
//           0x0FFC = Boot Loader Version Minor
//
//  XRAM
//       0x0000-0FFF 4K internal XRAM
//


// Boot version storage area
#define BootVersMinor ((BYTE code *) 0xFFC)
#define BootVersMajor ((BYTE code *) 0xFFD)


//  *** Global Values ***
//  These values are owned by BOOT.C module and
//  are "extern" to other modules.
//
#if defined(SIB_C)
  #define  _EXTRN_            // inside CAMP.C module
#else
  #define  _EXTRN_  extern    // all other modules
#endif

_EXTRN_ bit   task_flg;
_EXTRN_ BYTE  timer;    /* 10msec tick timer  */


// Software Name String
_EXTRN_ char SoftwareName[]
 #if defined(SIB_C)
  = App_Version_Name
 #endif
;


_EXTRN_ bit  sw_rst_flg;       // 1=execute full Software reset
_EXTRN_ bit  can_rst_flg;      // last RST cmd from CAN



// ES / Lock Status:
//   Bit 0 [0x01] = LOOP_LOCK, state of Lock continuity loop, 0=Loop Open (not connected), 1=Loop Closed (device connected)
//   Bit 1 [0x02] = DEV_LOCK, state of System Lock at device, 0=UnLock, 1=Lock
//   Bit 2 [0x04] = LOC_LOCK, state of Local Lock from device, 0=UnLock, 1=Lock
//   Bit 3 [0x08] = SYS_LOCK, state of System Lock going to device, 0=UnLock, 1=Lock
//   Bit 4 [0x10] = LOOP_ES, state of ES continuity loop, 0=Loop Open (not connected), 1=Loop closed (device connected)
//   Bit 5 [0x20] = DEV_ES, state of ES at device, 0=Run (relay on), 1=Stop (relay off)
//   Bit 6 [0x40] = LOC_ES, state of Local ES input from device, 0=Run (+24V present), 1=Stop
//   Bit 7 [0x80] = SYS_ES, state of ES output to device, 0=Run (+24V present), 1=Stop
_EXTRN_ BYTE xdata dib_esl_stat;
  #define  LOOP_LOCK 0x01
  #define  DEV_LOCK  0x02
  #define  LOC_LOCK  0x04
  #define  SYS_LOCK  0x08
  #define  LOOP_ES   0x10
  #define  DEV_ES    0x20
  #define  LOC_ES    0x40
  #define  SYS_ES    0x80


// Digital I/O Status:
//   Bit 0 [0x01] = DIn 1, 0=Off (low), 1=On (high)
//   Bit 1 [0x02] = DIn 2, 0=Off (low), 1=On (high)
//   Bit 2 [0x04] = DIn 3, 0=Off (low), 1=On (high)
//   Bit 3 [0x08] = DIn 4, 0=Off (low), 1=On (high)
//   Bit 4 [0x10] = DOut 1, 0=Off (high), 1=On (low)
//   Bit 5 [0x20] = DOut 2, 0=Off (high), 1=On (low)
//   Bit 6 [0x40] = DOut 3, 0=Off (high), 1=On (low)
//   Bit 7 [0x80] = DOut 4, 0=Off (high), 1=On (low)
_EXTRN_ BYTE xdata dib_dio_stat;
  #define  DIN_1    0x01
  #define  DIN_2    0x02
  #define  DIN_3    0x04
  #define  DIN_4    0x08
  #define  DOUT_1   0x10
  #define  DOUT_2   0x20
  #define  DOUT_3   0x40
  #define  DOUT_4   0x80


//  DIB State:
//   Bit 7 [0x80] = Reserved
//   Bit 6 [0x40] = Reserved
//   Bit 5 [0x20] = Reserved
//   Bit 4 [0x10] = Reserved
//
//   Bit 3 [0x08] = DIB State, bit 3
//   Bit 2 [0x04] = DIB State, bit 2
//   Bit 1 [0x02] = DIB State, bit 1
//   Bit 0 [0x01] = DIB State, bit 0
_EXTRN_ BYTE xdata dib_state;
  #define   INIT_ST     0
  #define   NOTRDY_ST   1
  #define   LOCK_ST     2
  #define   UNLOCK_ST   3


//  Comm Status:
//   Bit 0 [0x01] = COMM_OK, 1=Comm is active, 0=Comm is Idle (timeout)
//   Bit 1 [0x02] = COMM_ID, 1=ID data was sent
//   Bit 2 [0x04] = COMM_CFG, 1=ID data was sent
//   Bit 3 [0x08] = COMM_RUN, 1=RUN mode is active
//   Bit 4 [0x10] = Reserved
//   Bit 5 [0x20] = NV Defaults Loaded, 1=NV defaults were load since last clear cmd
//   Bit 6 [0x40] = Reset Occurred, 1=DIB Reset Occurred since last clear cmd
//   Bit 7 [0x80] = Comm Timout Occurred, 1=Timeout occurred since last clear cmd
_EXTRN_ BYTE xdata dib_comm_stat;
  #define  COMM_OK          0x01    // 1=Comm connection is active
  #define  COMM_ID          0x02    // 1=Device ID Data has been sent
  #define  COMM_CFG         0x04    // 1=DIB CFG data has been sent
  #define  COMM_RUN         0x08    // 1=RUN mode is active
  //                        0x10       // reserved
  #define  NVDEV_EVT        0x20       // 1=NV Defaults loaded
  #define  RST_EVT          0x40       // 1=Reset Occurrred
  #define  COMM_TMOUT_EVT   0x80       // 1=Comm Timeout Event Occurred


_EXTRN_ BYTE xdata dib_error;
  #define  DIB_NO_ERROR       0      // No Error
  #define  DIB_CFG_CRC_ERR    1      // Config CRC Fault
  #define  DIB_CFG_DEF_ERR    2      // Config Defaults Loaded
  #define  DIB_BADCRC_ERR     3      // Comm CRC error
  #define  DIB_BADCMD_ERR     4      // Comm Bad Command error
  #define  DIB_BADLEN_ERR     5      // Comm Bad Length error
  #define  DIB_FIFO_ERR       6      // Comm FIFO overrun error
  #define  DIB_TMOUT_ERR      7      // Comm Timeout error
  #define  DIB_NRDY_ERR       8      // Not Ready in RUN error
  #define  DIB_ESCAB_ERR      9      // EStop Cable Unplugged
  #define  DIB_LKCAB_ERR     10      // Lock Cable Unplugged
  #define  DIB_ESSTAT_ERR    11      // Sys EStop Status Error
  #define  DIB_LKSTAT_ERR    12      // Sys Lock Status Error
  #define  DIB_CANOVR_ERR    13      // CAN RX overrun error  (SIM ONLY)


_EXTRN_ BYTE xdata dib_err_cnt;  // Count of DIB Errors


_EXTRN_ BYTE xdata dipsw;
  #define  SW1   0x01           // DIPSW #1
  #define  SW2   0x02           // DIPSW #2
  #define  SW3   0x04           // DIPSW #3
  #define  SW4   0x08           // DIPSW #4 = ON = BOOT Mode on reset

_EXTRN_ WORD xdata crc_val;          // running CRC calc (used by crc_calc())


#if (BOARD == RSM)
_EXTRN_ bit   tbl_estop;        // 1= TM reports Table ESTOP condition
_EXTRN_ bit   sys_estop;        // 1= TM reports System ESTOP condition
_EXTRN_ bit   moten;            // 1=MOTEN relay ON
_EXTRN_ bit   rme;              // 1=TM requests Remote Motion Enable ON
_EXTRN_ bit   ac1_men;          // 1=AC1 requests MEN (AC1 0.7)
_EXTRN_ bit   elcc_mode;        // 1=ELCC mode (comm detected), 0=STC mode
_EXTRN_ bit   tbl_es_1;         // 1=Table Estop #1 is actived
_EXTRN_ bit   tbl_es_2;         // 1=Table Estop #2 is actived
#endif  // RSM


#if (BOARD == RSM)
/*  Port Usage - many unused pins tied to VIA pads noted: Vxx  */
sbit   VREF         = P0^0;   /* P0.0 VREF (analog) */
sbit   P0_1         = P0^1;   /* P0.1 TP1 via */
#define  TMR_ISR_BLIP   P0_1     /* blip each 10msec timer isr */
sbit   DE           = P0^2;   /* P0.2 Driver Enable (1=TX Enabled) */
sbit   RE_N         = P0^3;   /* P0.3 Receive Enable (0=RX Enabled) */
sbit   TX0          = P0^4;   /* P0.4 UART0 TX RS485 output */
sbit   RX0          = P0^5;   /* P0.5 UART0 RX RS485 input */
sbit   CAN_TX       = P0^6;   /* P0.6 CAN Comm */
sbit   CAN_RX       = P0^7;   /* P0.7 CAN Comm */

sbit   MOTEN_N      = P1^0;   /* P1.0 Motion Enable output, 0=Run, 1=Stop */
sbit   P1_1         = P1^1;   /* P1.1 Not Connected */
sbit   SYS_ES_STAT_N= P1^2;   /* P1.2 State of System Estop Relay, 0=Run, 1=Stop */
sbit   P1_3         = P1^3;   /* P1.3 Not Connected */
sbit   P1_4         = P1^4;   /* P1.4 Not Connected */
sbit   P1_5         = P1^5;   /* P1.5 Not Connected */
sbit   P1_6         = P1^6;   /* P1.6 Not Connected */
sbit   P1_7         = P1^7;   /* P1.7 Not Connected */

sbit   P2_0         = P2^0;   /* P2.0 Not Connected */
sbit   P2_1         = P2^1;   /* P2.1 Not Connected */
sbit   P2_2         = P2^2;   /* P2.2 Not Connected */
sbit   P2_3         = P2^3;   /* P2.3 Not Connected */
sbit   P2_4         = P2^4;   /* P2.4 Not Connected */
sbit   P2_5         = P2^5;   /* P2.5 Not Connected */
sbit   P2_6         = P2^6;   /* P2.6 Not Connected */
sbit   P2_7         = P2^7;   /* P2.7 Not Connected */

sbit   LED1_N       = P3^0;   /* P3.0 Status LED #1 Output, 0=On, 1=Off */
  #define  STOP_LED_N  LED1_N   /* RJ45 YELLOW LED */
sbit   LED2_N       = P3^1;   /* P3.1 Status LED #2 Output, 0=On, 1=Off */
  #define  LINK_LED_N  LED2_N   /* RJ45 GREEN Lamp */
sbit   P3_2         = P3^2;   /* P3.2 TP3 via */
#define  MAIN_BLIP    P3_2      /* test Blip each main loop */
sbit   P3_3         = P3^3;   /* P3.3 Not Connected */
sbit   LED3_N       = P3^4;   /* P3.4 Status LED #3 Output, 0=On, 1=Off */
  #define  BLINK_LED_N  LED3_N
sbit   LED4_N       = P3^5;   /* P3.5 Status LED #4 Output, 0=On, 1=Off */
  #define  STAT_LED_N   LED4_N
sbit   P3_6         = P3^6;   /* P3.6 Not Connected */
sbit   P3_7         = P3^7;   /* P3.7 TP2 via */
#define  UART_BLIP   P3_7       /* Test blip each UART ISR */

// Note: P4 ports are not bit addressible
#define  DIPSW1       0x01    /* P4.0 DIPSW #1 Input, 0=On, 1=Off */
#define  DIPSW2       0x02    /* P4.1 DIPSW #2 Input, 0=On, 1=Off */
#define  DIPSW3       0x03    /* P4.2 DIPSW #3 Input, 0=On, 1=Off */
#define  DIPSW4       0x04    /* P4.3 DIPSW #4 Input, 0=On, 1=Off */
//     P4_4           0x10    /* P4.4 (spare) */
//     P4_5           0x20    /* P4.5 (spare) */
//     P4_6           0x40    /* P4.6 (spare) */
//     P4_7           0x80    /* P4.7 (spare) */

#else      // all other BOARDS

/*  Port Usage - many unused pins tied to VIA pads noted: Vxx  */
sbit   VREF         = P0^0;   /* P0.0 VREF (analog) */
sbit   P0_1         = P0^1;   /* P0.1 TP1 via */
#define  TMR_ISR_BLIP   P0_1     /* blip each 10msec timer isr */
sbit   DE           = P0^2;   /* P0.2 Driver Enable (1=TX Enabled) */
sbit   RE_N         = P0^3;   /* P0.3 Receive Enable (0=RX Enabled) */
sbit   TX0          = P0^4;   /* P0.4 UART0 TX RS485 output */
sbit   RX0          = P0^5;   /* P0.5 UART0 RX RS485 input */
sbit   CAN_TX       = P0^6;   /* P0.6 CAN Comm */
sbit   CAN_RX       = P0^7;   /* P0.7 CAN Comm */

sbit   SE_ST        = P1^0;   /* P1.0 State of System E-Stop Output, 0=Run, 1=Stop */
sbit   LE_ST        = P1^1;   /* P1.1 Local E-Stop Input, 0=Run, 1=Stop */
sbit   SS_ST        = P1^2;   /* P1.2 State of System E-Stop at Device, 0=Run, 1=Stop */
sbit   EL_ST        = P1^3;   /* P1.3 State of ES continuity loop, 0=Loop closed (device connected), 1=Loop Open (not connected) */
sbit   LK_ST        = P1^4;   /* P1.4 State of System Lock going to device, 0=UnLock, 1=Lock */
sbit   SL_ST        = P1^5;   /* P1.5 State of System Lock at device, 0=UnLock, 1=Lock */
sbit   LL_ST        = P1^6;   /* P1.6 State of Local Lock from device, 0=UnLock, 1=Lock */
sbit   LP_ST        = P1^7;   /* P1.7 State of Lock continuity loop, 0=Loop Closed (device connected), 1=Loop Open (not connected) */

sbit   DO1          = P2^0;   /* P2.0 Digital Output #1, 0=Off (low), 1=On (high) */
sbit   DO2          = P2^1;   /* P2.1 Digital Output #2, 0=Off (low), 1=On (high) */
sbit   DO3          = P2^2;   /* P2.2 Digital Output #3, 0=Off (low), 1=On (high) */
sbit   DO4          = P2^3;   /* P2.3 Digital Output #4, 0=Off (low), 1=On (high) */
sbit   DI1          = P2^4;   /* P2.4 Digital Input #1, 0=Off (high), 1=On (low) */
sbit   DI2          = P2^5;   /* P2.5 Digital Input #2, 0=Off (high), 1=On (low) */
sbit   DI3          = P2^6;   /* P2.6 Digital Input #3, 0=Off (high), 1=On (low) */
sbit   DI4          = P2^7;   /* P2.7 Digital Input #4, 0=Off (high), 1=On (low) */

sbit   LED1_N       = P3^0;   /* P3.0 Status LED #1 Output, 0=On, 1=Off */
  #define  LINK_LED_N  LED1_N   /* RJ45 YELLOW Lamp */
sbit   LED2_N       = P3^1;   /* P3.1 Status LED #2 Output, 0=On, 1=Off */
  #define  STOP_LED_N  LED2_N   /* RJ45 GREEN LED */
sbit   P3_2         = P3^2;   /* P3.2 TP3 via */
#define  MAIN_BLIP    P3_2      /* test Blip each main loop */
sbit   MON_V24      = P3^3;   /* P3.3 24V Voltage Monitor (analog) */
sbit   LED3_N       = P3^4;   /* P3.4 Status LED #3 Output, 0=On, 1=Off */
  #define  BLINK_LED_N  LED3_N
sbit   LED4_N       = P3^5;   /* P3.5 Status LED #4 Output, 0=On, 1=Off */
  #define  STAT_LED_N   LED4_N
sbit   LK_DRV_N     = P3^6;   /* P3.6 Lock Output Drive, 0=On (Unlock), 1=Off (Lock) */
sbit   P3_7         = P3^7;   /* P3.7 TP2 via */
#define  UART_BLIP   P3_7       /* Test blip each UART ISR */

// Note: P4 ports are not bit addressible
#define  DIPSW1       0x01    /* P4.0 DIPSW #1 Input, 0=On, 1=Off */
#define  DIPSW2       0x02    /* P4.1 DIPSW #2 Input, 0=On, 1=Off */
#define  DIPSW3       0x03    /* P4.2 DIPSW #3 Input, 0=On, 1=Off */
#define  DIPSW4       0x04    /* P4.3 DIPSW #4 Input, 0=On, 1=Off */
//     P4_4           0x10    /* P4.4 (spare) */
//     P4_5           0x20    /* P4.5 (spare) */
//     P4_6           0x40    /* P4.6 (spare) */
//     P4_7           0x80    /* P4.7 (spare) */
#endif   // other BOARDS


#undef _EXTRN_

/* Prototypes for functions in DIB.C */
/*** Function prototypes ***/
void main (void);
void init(void);
void delay(int dly);
void do_sw_reset(void);
void shut_down(void);
void do_debug_exit(void);
void dib_set_estop(BYTE on);
void dib_set_lock(BYTE on);
void dib_set_dout(BYTE sel, BYTE on);
void calc_crc(BYTE val);
void dib_set_error(BYTE err);
#if (BOARD == SIB)
void esl_sim_set(BYTE new_esl);
void din_sim_set(BYTE new_din);
#elif (BOARD == RSM)
void moten_update(void);
#endif // SIB
BYTE dib_check_stat(void);



/* end SIB.H */
