/*  CAN.H   -  CAN defines for F580 CAN routines  */


#if !defined(BYTE_DEF)
  typedef unsigned char BYTE;
  typedef unsigned int WORD;
  typedef unsigned long;
  #define BYTE_DEF
#endif

//  *** Global Values ***
//  These values are owned by CAN.C module and
//  are "extern" to other modules.
//
#ifdef CAN_C
  #define  _EXTRN_            // inside UART.C module
#else
  #define  _EXTRN_  extern    // all other modules
#endif


#if USE_CAN     // used for SIB, ESM

#if (BOARD == SIB)
/*
|  *** Summary of CAN Object Usage for SIB ***
|
|   obj  dir  Msg      ID    Mask      Usage
|-----------------------------------------------------------------
|    1   TX   SIxx  620-63F  0x7FF     All Send Messages
|    2   RX   NS1   602-606  0x7FF     DIB State Cmds Messages
|    3   RX   NS8   608      0x7FF     NS8 Act Cmd message
|
|
*/

//  *** Configuration Defines ***
//  To save memory and processing time, only define the maximum
//  number of RX object required.   Currently as many as 16 objects
//  can be handled (1 TX + 15 RX).  This can easily be expanded to
//  the full 32 if needed.
#define  CAN_NUM_OBJ    3              // # of OBJ's to handle (MAX 16)


//  CAN message ID's used by ELCC System
#define   NC1_ID       0x201   /* Net Control Status */
#define   NC2_ID       0x202   /* Net Control Version data */
#define   NC3_ID       0x203   /* TDS Heartbeat */
#define   NC4_ID       0x204   /* EC Cmd Response */
#define   NC8_ID       0x208   /* Net Control Action Request */
#define   EC1_ID       0x301   /* ELCS Status */
#define   EC2_ID       0x302   /* ELCS Version data */
#define   EC3_ID       0x303   /* NC Action cmd response */
#define   EC8_ID       0x308   /* ELCS Action cmd to NC */
#define   EC9_ID       0x309   /* ELCS Action cmd to DS */
#define   DB1_BASE_ID  0x401   /* DIB Status ch:0-F */
#define   DB2_BASE_ID  0x402   /* DIB Config ch:0-F */
#define   DB3_BASE_ID  0x403   /* DIB Version ch:0-F */
#define   DB4_BASE_ID  0x404   /* DIB Name ch:0-F */
#define   DS1_ID       0x501   /* Display Status */
#define   DS2_ID       0x502   /* Display version */
#define   DS3_ID       0x503   /* EC Cmd response */
#define   DS4_ID       0x504   /* NC Cmd response */

//  CAN message ID's used by ELCC Simulator
#define   NS1_ID       0x601   /* Network Simulator Status */
#define   NS2_ID       0x602   /* DIB 1-4 State Cmd */
#define   NS3_ID       0x603   /* DIB 5-8 State Cmd */
#define   NS4_ID       0x604   /* DIB 9-12 State Cmd */
#define   NS5_ID       0x605   /* DIB 13-16 State Cmd */
#define   NS6_ID       0x606   /* NS Version */
#define   NS8_ID       0x608   /* NS Action Cmd */
#define   SM11_BASE_ID 0x611   /* SM11-SM14 SIM Status */
#define   SM18_BASE_ID 0x618   /* SM18-SM1B SIM Version */
#define   SI20_BASE_ID 0x620   /* SI20-SI2F DIB Status */
#define   SI30_BASE_ID 0x630   /* SI30-SI3F DIB Version */
#define   ACT_RSP_ID   0x640   /* Act Response */


//  Action Commands
/* Common Commands */
#define   ACT_NOP            0x00     // NoOp - echo data
#define   ACT_RST            0x01     // Reset device
#define   ACT_GET_AVER       0x02     // request APP Version
#define   ACT_GET_BVER       0x03     // request BOOT Version
#define   ACT_SET_CFG        0x04     // Set Config parameter
#define   ACT_GET_CFG        0x05     // Get Config Parameter
#define   ACT_GET_CFG_DEF    0x06     // Get Config Default Value
#define   ACT_SET_CFG_DEF    0x07     // Set NVCFG Defaults


#define   ACT_SET_PCFG_0     0x10     // Set Port Config Part 0
#define   ACT_SET_PCFG_1     0x11     // Set Port Config Part 1
#define   ACT_SET_PCFG_2     0x12     // Set Port Config Part 2
#define   ACT_SET_PCFG_3     0x13     // Set Port Config Part 3
#define   ACT_SET_PCFG_4     0x14     // Set Port Config Part 4
#define   ACT_GET_PCFG_0     0x20     // Get Port Config Part 0
#define   ACT_GET_PCFG_1     0x21     // Get Port Config Part 1
#define   ACT_GET_PCFG_2     0x22     // Get Port Config Part 2
#define   ACT_GET_PCFG_3     0x23     // Get Port Config Part 3
#define   ACT_GET_PCFG_4     0x24     // Get Port Config Part 4
#define   ACT_SAV_PCFG       0x30     // Save Port Config to NV

#elif (BOARD == ESM)
/*
|  *** Summary of CAN Object Usage for ESM ***
|
|   obj  dir  Msg      ID    Mask      Usage
|-----------------------------------------------------------------
|    1   TX   TM7   207      0x7FF     All Send Messages
|    2   RX   TM1   201      0x7FF     Table Module Status #1
|    3   RX   TM2   202      0x7FF     Table Module Status #2
|    4   RX   AC1   401      0x7FF     Aux Control
|
|
*/

//  *** Configuration Defines ***
//  To save memory and processing time, only define the maximum
//  number of RX object required.   Currently as many as 16 objects
//  can be handled (1 TX + 15 RX).  This can easily be expanded to
//  the full 32 if needed.
#define  CAN_NUM_OBJ    4              // # of OBJ's to handle (MAX 16)

//  AXUM CAN message ID's
#define   TM1_ID   0x201   /* XYZ position status */
#define   TM2_ID   0x202   /* PR position status */
#define   TM3_ID   0x203   /* Cmd Response to HC */
#define   TM4_ID   0x204   /* Cmd Response to AC */
#define   TM5_ID   0x205   /* Cmd to HC */
#define   TM6_ID   0x206   /* Cmd to SD */
#define   TM7_ID   0x207   /* status from ESM */
#define   TM8_ID   0x208   /* Home Delta */
#define   HC1_ID   0x301   /* Handheld Control */
#define   HC2_ID   0x302   /* Handheld Command */
#define   HC3_ID   0x303   /* Handheld Cmd Response to TM */
#define   AC1_ID   0x401   /* Aux Control */
#define   AC2_ID   0x402   /* Aux Command */
#define   SD1_ID   0x601   /* Display status */
#define   SD2_ID   0x602   /* Cmd to SD */


#endif  // BOARD type



_EXTRN_ BYTE xdata can_tx_data[8];    /* data to transmit */
_EXTRN_ bit can_tx_busy;  /* 1 = current TX in progress (don't call can_send()) */

//  For each RX object in use, define an 10 byte buffer
//  to hold 8 bytes of RX data and 2 bytes for RX ID.
//     data[0..7] = actual data bytes received
//     data[8] = LSB of actual RX ID
//     data[9] = MSB of actual RX ID
//  Define a RX flag which is set when data is stored in buffer.
#if CAN_NUM_OBJ >= 2
  _EXTRN_ BYTE xdata can_rx2_data[10];  /* data received from obj 2 */
  _EXTRN_ bit can_rx2_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx2_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 3
  _EXTRN_ BYTE xdata can_rx3_data[10];  /* data received from obj 3 */
  _EXTRN_ bit can_rx3_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx3_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 4
  _EXTRN_ BYTE xdata can_rx4_data[10];  /* data received from obj 4 */
  _EXTRN_ bit can_rx4_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx4_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 5
  _EXTRN_ BYTE xdata can_rx5_data[10];  /* data received from obj 5 */
  _EXTRN_ bit can_rx5_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx5_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 6
  _EXTRN_ BYTE xdata can_rx6_data[10];  /* data received from obj 6 */
  _EXTRN_ bit can_rx6_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx6_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 7
  _EXTRN_ BYTE xdata can_rx7_data[10];  /* data received from obj 7 */
  _EXTRN_ bit can_rx7_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx7_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 8
  _EXTRN_ BYTE xdata can_rx8_data[10];  /* data received from obj 8 */
  _EXTRN_ bit can_rx8_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx8_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 9
  _EXTRN_ BYTE xdata can_rx9_data[10];  /* data received from obj 9 */
  _EXTRN_ bit can_rx9_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx9_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 10
  _EXTRN_ BYTE xdata can_rx10_data[10];  /* data received from obj 10 */
  _EXTRN_ bit can_rx10_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx10_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 11
  _EXTRN_ BYTE xdata can_rx11_data[10];  /* data received from obj 11 */
  _EXTRN_ bit can_rx11_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx11_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 12
  _EXTRN_ BYTE xdata can_rx12_data[10];  /* data received from obj 12 */
  _EXTRN_ bit can_rx12_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx12_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 13
  _EXTRN_ BYTE xdata can_rx13_data[10];  /* data received from obj 13 */
  _EXTRN_ bit can_rx13_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx13_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 14
  _EXTRN_ BYTE xdata can_rx14_data[10];  /* data received from obj 14 */
  _EXTRN_ bit can_rx14_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx14_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 15
  _EXTRN_ BYTE xdata can_rx15_data[10];  /* data received from obj 15 */
  _EXTRN_ bit can_rx15_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx15_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 16
  _EXTRN_ BYTE xdata can_rx16_data[10];  /* data received from obj 16 */
  _EXTRN_ bit can_rx16_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx16_cnt;       /* count # of packets rcv'd */
#endif

_EXTRN_ WORD xdata can_timer;           /* inc every 1.0msec */
_EXTRN_ BYTE xdata rx_pkt_cnt, tx_pkt_cnt;  /* inc each RX, TX packet */
_EXTRN_ BYTE xdata can_stat;            /* CAN status register image */
_EXTRN_ BYTE xdata can_overrun_cnt;     /* # of overrun packets */
_EXTRN_ WORD xdata can_overrun_id;      /* most recent CAN ID of overrun */
_EXTRN_ bit  can_boff;                  /* 1=current in BUSOFF state */
_EXTRN_ BYTE xdata can_lerr;            /* Last Error */
_EXTRN_ BYTE xdata can_ecnt;            /* # of errors reported */
_EXTRN_ BYTE xdata can_stat_cnt;        /* # of status interrupts */
_EXTRN_ BYTE xdata can_tx_tmr;          /* TX timeout timer (x10msec) */

_EXTRN_ WORD xdata can_tx_id;           /* ID of last TX pkt */


#if (BOARD == SIB)
_EXTRN_ bit  can_si20_flag;             /* 1=time to send SI20 message */
_EXTRN_ bit  can_si30_flag;             /* 1=time to send SI30 message */

_EXTRN_ WORD xdata  can_stat_tx_id;     /* SIM Status ID */
_EXTRN_ WORD xdata  can_vers_tx_id;     /* SIM Version ID */
_EXTRN_ WORD xdata  can_cmd_rx_id;      /* NS Cmd ID */
_EXTRN_ BYTE xdata  can_act_id;         /* Act Cmd ID */

_EXTRN_ bit can_ns2_ok;               /* 1=NS2 RX valid */
_EXTRN_ WORD can_rx2_timer;           /* EC1 timeout timer */


// Last send status values
_EXTRN_ BYTE xdata  last_esl_stat;
_EXTRN_ BYTE xdata  last_dipsw;
_EXTRN_ BYTE xdata  last_dio_stat;
_EXTRN_ BYTE xdata  last_state;
_EXTRN_ BYTE xdata  last_err;
_EXTRN_ BYTE xdata  last_comm_stat;

#elif (BOARD == ESM)
_EXTRN_ bit can_rx2_ok;               /* 1=RX2 valid, 0=timeout */
_EXTRN_ bit can_rx3_ok;               /* 1=RX3 valid, 0=timeout */
_EXTRN_ bit can_rx4_ok;               /* 1=RX4 valid, 0=timeout */
_EXTRN_ WORD can_rx2_timer;           /* RX2 timeout timer */
_EXTRN_ WORD can_rx3_timer;           /* RX3 timeout timer */
_EXTRN_ WORD can_rx4_timer;           /* RX4 timeout timer */
_EXTRN_ bit can_tm7_flag;             /* 1=time to send TM7 */


#endif // BOARD


_EXTRN_ bit can_rst_flag;

//  *** Function Prototypes ***
void can_init(void);
void can_update(void);
void can_set_rx_obj(
    BYTE  obj,       /* object #, 2..32 */
    WORD   id,       /* message ID,  0x000-0x7FF */
    WORD mask        /* ID mask, 1=must match, 0=skip bit */
    );
void can_send(WORD id);
void can_show_stat(void);
void can_tmr_task(void);


#if (BOARD == SIB)
void can_send_si20(void);
void can_send_si30(void);
void can_decode_ns2(void);
void can_clear_ns2(void);
void can_check_errors(void);
void can_decode_act(void);
#elif  (BOARD == ESM)
void can_decode_tm1(void);
void can_decode_tm2(void);
void can_send_tm7(void);
#endif  // BOARD

#endif  // USE_CAN

#undef _EXTRN_

