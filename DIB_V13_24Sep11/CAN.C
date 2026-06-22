/*
|=========================================================================
|
|  CAN.C  -  CAN routines for Cygnal C8051F560
|
|  This modules includes the necessary routines for CAN interface
|  using the Cygnal C8051F580 processor.   All of the special
|  CAN periperal tasks are handled here.  The most application specific
|  logic is handled outside this module.
|
|  Functions included in this module:
|     CAN_INIT()  -  initialize CAN controller
|     CAN_UPDATE()  -  process CAN task functions
|     CAN_TMR_TASK()  -  execute CAN tasks from timer IRQ
|     CAN_SET_RX_OBJ()  -  setup object for RX
|     CAN_SET_TX_OBJ()  -  setup object for TX
|     CAN_SEND()  -   send CAN data message
|     CAN_SHOW_STAT()   -   show CAN debug status data
|     CAN_INT_HDL()  -  CAN interrupt handler
|     CAN_PRT_DAT() - print 8 data bytes
|     CAN_SEND_SI20()  -  Format and send SI20 status pkt
|     CAN_SEND_SI30()  -  Format and send SI30 Verson pkt
|     CAN_decode_ns2() - decode and process received NS2 msg
|     CAN_CLEAR_NS2()  -  clear NS2 status data
|     CAN_CHECK_ERRORs() - check for and handle CAN errors
|     CAN_DECODE_ACT()  - decode ACTION cmd messages
|
|
|  General Notes of Interest:
|    1) Only 11-bit ID's are supported.  XTD not used.
|    2) Remote Frames are not supported.
|    3) All Transmit messages use message object #1.  Only one
|       TX message can be active at once.   TX_BUSY_FLAG indicates
|       state of transmit logic and caller should wait until
|       previous message is complete before sending next msg.
|    4) All other messages objects are available for RX objects
|    5) FIFO mode not currently utilized.  Each RX object is
|       double buffered in that when message is received it is
|       copied to a private buffer which the application must
|       empty before a new message arrives.  If a new message
|       arrives before the buffer is read, then an overrun
|       condition will occur and the new data will overwrite the
|       old data with unpredicable results.
|    6) RX messages do not report the exact ID value received, rather
|       only the data.  It is assumed that for most applications
|       this information is not needed and not included for sake
|       of efficiency.  Likewise the number of data bytes received
|       is not reported, since in most applications all 8 bytes
|       are used.
|    7) The F580 utilizes the Bosch C_CAN periperal which supports
|       a total of 32 simulatenous message objects.  One of these
|       is dedicated here for all Transmit messages and the remaining
|       objects can be setup for RX messages with specific ID's.
|       Since most applications will not require all 32 objects, the
|       amount of code and memory storage can be optimzed somewhat
|       for only the required number of objects.   The define for
|       CAN_NUM_OBJ should be configured in the CAN.H file for the
|       maximum number of objects required.
|
|=========================================================================
*/


#include "compiler_defs.h"    // Compiler macros
#include "C8051F500_defs.h"   // Register Defines
#include <stdio.h>       // printf...
#include <ctype.h>       // isprint()
#include "dib.h"
#include "cfg.h"     // CFG defines
#include "comm.h"    // COMM defines

#define  CAN_C           // Take ownership of CAN values
#include "can.h"
#undef   CAN_C

#if USE_CAN     // used for SIB, ESM

/* ========================================================================= */
/*                                                                           */
/*                 Global Varibles                                           */
/*                                                                           */
/* ========================================================================= */


// *** local variables ***


/* ========================================================================= */
/*                                                                           */
/*                 Functions                                                 */
/*                                                                           */
/* ========================================================================= */

/* local prototypes */
static void can_set_tx_obj(
    BYTE  obj       /* object #, 2..32 (normally only 1 is used for TX) */
    );
BYTE get_dev_num(WORD rsp_id);
void can_prt_dat(BYTE buf[]);

/*
|----------------------------------------------------------------------------
| CAN_INIT()  -  initialize CAN controller
|
| Initialization of CAN Controller and routines.   This routine must be called
| once during system initialization to setup the hardware and software items
| as required.
|
| Notes:
|   1)  This call should be made after hardware crossbar and I/O ports
|       have been configured.  Also serial ports for printf's must be
|       configured (unless printf's are removed below).
|
|--------------------------------------------------------------------------
*/
void can_init(void)
{
    BYTE i;


    /* Assumes Crossbar and CAN TX pin have been previously setup */

    SFRPAGE = CAN0_PAGE;   // CAN register page (C)
    CAN0CFG = 0x00;        // (0C) CAN Clk = Sysclock / 1 (24.000mhz)
    CAN0CN = 0x41;         // (0C) CCE=1, INIT=1

    //  Setup Bit Timing - Based on 24.000mhz clock
    //
    //                                              |15--Bit Timing Reg--0 |      |Frame
    //  baud | N  BRP tq (ns)| sync tseg1 tseg2 |sjw|x ts2 ts1 sjw   brp   |      | Time
    // ------+---+---+-------+-----+-----+------+---+-+---+----+--+--------|------+------
    //  125K | 24  8  333.3  |  1    16     7   | 4 |0 110.1111.11 00.0111 | 6FC7h| 896us
    //  250K | 16  6  250    |  1    10     5   | 4 |0 100.1001.11 00.0101 | 49C5h| 448us
    //  400K | 15  4  166.6  |  1     9     5   | 4 |0 100.1000.11 00.0011 | 48C3h|
    //  500K | 16  3  125    |  1    10     5   | 4 |0 100.1001.11 00.0010 | 49C2h| 224us
    // 1000K | 24  1  41.6   |  1    16     7   | 4 |0 110.1111.11 00.0000 | 6FC0h| 112us
    //
    // Nominal Frame time assumes 47bit frame header + 64bits data = 111bits total
    //

#if (BOARD == ESM)    // AXUM is 125KBPS
    CAN0BT = 0x6FC7;       // (0C)(SFR16) Bit Timing Registier: 125kbit
    CAN0BRPE = 0x00;       // (0C) BRP prescaler extension
#else                 // SIM is 250Kbps
    CAN0BT = 0x49C5;       // (0C)(SFR16) Bit Timing Registier: 250kbit
    CAN0BRPE = 0x00;       // (0C) BRP prescaler extension
#endif

    // clear message valid bits in ALL objects
    CAN0IF1CM = 0x00FF;      // (SFR16) Command Mask Reg 1: WR+MSK+ARB+Ctl+TxR+DatA+DatB
                             //  (Transfer all fields)

    CAN0IF1M1 = 0xFFFF;      // (SFR16) MASK1 = 0xFFFF (all bits checked)
    CAN0IF1M2 = 0xFFFF;      // (SFR16) MASK2 = 0xFFFF
    CAN0IF1A1 = 0x0000;      // (SFR16) ARB1 = 0x0000
    CAN0IF1A2 = 0x0000;      // (SFR16) ARB2 = 0x0000, MSGVAL=0
    CAN0IF1MC = 0x0000;      // (SFR16) Control = 0x0000
    CAN0IF1DA1 = 0x0000;     // (SFR16) DATA_A1 = 0x0000
    CAN0IF1DA2 = 0x0000;     // (SFR16) DATA_A2 = 0x0000
    CAN0IF1DB1 = 0x0000;     // (SFR16) DATA_B1 = 0x0000
    CAN0IF1DB2 = 0x0000;     // (SFR16) DATA_B2 = 0x0000

    // for each object, write message values
    for(i=1; i<=32; i++){
        CAN0IF1CR = i;         /* object # */
        // Note: busy poll probably not required since it is faster than we can loop..
        while (CAN0IF1CRH & 0x80) {}       // Poll on Busy bit
    }

    // Configure Object #1 as dedicated sender
    can_set_tx_obj(1);

    // Clear all data values
    can_timer = 0;
#if CAN_NUM_OBJ >= 2
    can_rx2_flag = 0;
    can_rx2_cnt = 0;
#endif
#if CAN_NUM_OBJ >= 3
    can_rx3_flag = 0;
    can_rx3_cnt = 0;
#endif
#if CAN_NUM_OBJ >= 4
    can_rx4_flag = 0;
    can_rx4_cnt = 0;
#endif
#if CAN_NUM_OBJ >= 5
    can_rx5_flag = 0;
    can_rx5_cnt = 0;
#endif
#if CAN_NUM_OBJ >= 6
    can_rx6_flag = 0;
    can_rx6_cnt = 0;
#endif
#if CAN_NUM_OBJ >= 7
    can_rx7_flag = 0;
    can_rx7_cnt = 0;
#endif
#if CAN_NUM_OBJ >= 8
    can_rx8_flag = 0;
    can_rx8_cnt = 0;
#endif
#if CAN_NUM_OBJ >= 9
    can_rx9_flag = 0;
    can_rx9_cnt = 0;
#endif
#if CAN_NUM_OBJ >= 10
    can_rx10_flag = 0;
    can_rx10_cnt = 0;
#endif
#if CAN_NUM_OBJ >= 11
    can_rx11_flag = 0;
    can_rx11_cnt = 0;
#endif
#if CAN_NUM_OBJ >= 12
    can_rx12_flag = 0;
    can_rx12_cnt = 0;
#endif
#if CAN_NUM_OBJ >= 13
    can_rx13_flag = 0;
    can_rx13_cnt = 0;
#endif
#if CAN_NUM_OBJ >= 14
    can_rx14_flag = 0;
    can_rx14_cnt = 0;
#endif
#if CAN_NUM_OBJ >= 15
    can_rx15_flag = 0;
    can_rx15_cnt = 0;
#endif
#if CAN_NUM_OBJ >= 16
    can_rx16_flag = 0;
    can_rx16_cnt = 0;
#endif

    for (i = 0; i < 10; i++) {
        can_tx_data[i] = 0x00;
#if CAN_NUM_OBJ >= 2
        can_rx2_data[i] = 0x00;
#endif
#if CAN_NUM_OBJ >= 3
        can_rx3_data[i] = 0x00;
#endif
#if CAN_NUM_OBJ >= 4
        can_rx4_data[i] = 0x00;
#endif
#if CAN_NUM_OBJ >= 5
        can_rx5_data[i] = 0x00;
#endif
#if CAN_NUM_OBJ >= 6
        can_rx6_data[i] = 0x00;
#endif
#if CAN_NUM_OBJ >= 7
        can_rx7_data[i] = 0x00;
#endif
#if CAN_NUM_OBJ >= 8
        can_rx8_data[i] = 0x00;
#endif
#if CAN_NUM_OBJ >= 9
        can_rx9_data[i] = 0x00;
#endif
#if CAN_NUM_OBJ >= 10
        can_rx10_data[i] = 0x00;
#endif
#if CAN_NUM_OBJ >= 11
        can_rx11_data[i] = 0x00;
#endif
#if CAN_NUM_OBJ >= 12
        can_rx12_data[i] = 0x00;
#endif
#if CAN_NUM_OBJ >= 13
        can_rx13_data[i] = 0x00;
#endif
#if CAN_NUM_OBJ >= 14
        can_rx14_data[i] = 0x00;
#endif
#if CAN_NUM_OBJ >= 15
        can_rx15_data[i] = 0x00;
#endif
#if CAN_NUM_OBJ >= 16
        can_rx16_data[i] = 0x00;
#endif

    }
    rx_pkt_cnt = 0;
    tx_pkt_cnt = 0;
    can_tx_busy = 0;

    can_boff = 0;

    can_timer = 0;
    can_overrun_cnt = 0;
    can_lerr = 0;            /* Last Error */
    can_ecnt = 0;            /* # of errors reported */
    can_stat_cnt = 0;        /* # of status interrupts */

    // clear INIT and CCE bits, set IE
    CAN0CN = 0x02;   // (0C)
//    EIP2 |= 0x02;  /* PCAN0=1, high priority interrupt */
    EIP2 &= ~0x02;  /* PCAN0=0, low priority interrupt */
    EIE2 |= 0x02;  /* ECAN0=1, enable CAN interrupts */


#if (BOARD == SIB)
    // Select message ID's according to Node Number:
    //
    //  Node   TX Stat   TX Vers   RX Cmd   ActID
    //    0    SI20 620  SI30 630  NS2 602  20
    //    1    SI21 621  SI31 631  NS2 602  21
    //    2    SI22 622  SI32 632  NS2 602  22
    //    3    SI23 623  SI33 633  NS2 602  23
    //    4    SI24 624  SI34 634  NS3 603  24
    //    5    SI25 625  SI35 635  NS3 603  25
    //    6    SI26 626  SI36 636  NS3 603  26
    //    7    SI27 627  SI37 637  NS3 603  27
    //    8    SI28 628  SI38 638  NS4 604  28
    //    9    SI29 629  SI39 639  NS4 604  29
    //   10    SI2A 62A  SI3A 63A  NS4 604  2A
    //   11    SI2B 62B  SI3B 63B  NS4 604  2B
    //   12    SI2C 62C  SI3C 63C  NS5 605  2C
    //   13    SI2D 62D  SI3D 63D  NS5 605  2D
    //   14    SI2E 62E  SI3E 63E  NS5 605  2E
    //   15    SI2F 62F  SI3F 63F  NS5 605  2F
    //
    can_stat_tx_id = SI20_BASE_ID + (BYTE)config[CFG_SIB_NODE];
    can_vers_tx_id = SI30_BASE_ID + (BYTE)config[CFG_SIB_NODE];

    can_cmd_rx_id = NS2_ID + ((BYTE)config[CFG_SIB_NODE]>>2);
    can_act_id = 0x20 + (BYTE)config[CFG_SIB_NODE];


    // Setup RX objects
    can_set_rx_obj(2, can_cmd_rx_id, 0x7FF);
    can_clear_ns2();  // clear NS2 status

    can_set_rx_obj(3, NS8_ID, 0x7FF);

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
    can_set_rx_obj(2, TM1_ID, 0x7FF);  /* 201 */
    can_set_rx_obj(3, TM2_ID, 0x7FF);  /* 202 */
    can_set_rx_obj(4, AC1_ID, 0x7FF);  /* 401 */

#endif // BOARD


    can_rst_flg = 1;    // start set, allows looking for 0->1 edge

    SFRPAGE = ACTIVE_PAGE;  /* Default SFR page (0) */

}


/*
|--------------------------------------------------------------------------
|   CAN_UPDATE()  -  process CAN task functions
|
|   This routine is called periodically from the main loop
|   to process and update misc. CAN task functions.
|
|   Normally this routine is called every 1msec in Run Mode, however
|   rate can be slower in init and debug modes.
|
|   Actions here are application specific and this routine will
|   need to be modified as needed for any specific application.
|--------------------------------------------------------------------------
*/
void can_update(void){
//    BYTE ch;
//    static BYTE xdata ck_ch;

#if (BOARD == SIB)

    static BYTE xdata si20_dly = 0;
    static BYTE xdata si30_dly = 0;

    /* Note:  Most RX packets are handled directly by the
     | associated task managers elsewhere.   Here we only need
     | to handle RX packets which are common to all devices.
     */

    if(can_rx2_flag){  // NS2
//        if((BYTE)config[CFG_DB_PRT] & DBPRT_RAWCAN_10) {
//            printf("\nCAN RX NS2   ID:%bX%02bX", can_rx2_data[9], can_rx2_data[8]);
//            can_prt_dat(can_rx2_data);
//        }
        can_decode_ns2();
        can_rx2_flag = 0;
        can_rx2_timer = 0;
        if(!can_ns2_ok){
            can_ns2_ok = 1;
//            printf("\nNS2 OK");
        }
    }
    else {  /* no RX2 data */
        if((config[CFG_CAN_NS2_RX_TMOUT] != 0)
          && (can_rx2_timer > config[CFG_CAN_NS2_RX_TMOUT])){  /* 2.0 second */
            if(can_ns2_ok){
//                printf("\nNS2 timeout");
                can_ns2_ok = 0;
                can_clear_ns2();  // clear NS2 status
            }
        }
    }

    /* Check for Action Cmd Packets */
    if(can_rx3_flag && !can_tx_busy){
        // Handle Action cmds from NS
        // (Note: don't process unless tx_busy is clear, since we need to send response)
        can_decode_act();
        can_rx3_flag = 0;
    }


    // check if any status values have changed since last CAN TX
    // If so trigger SI20 send
    // Otherwise SI20 is send on a slow periodic basis (250ms)
    if((last_esl_stat != dib_esl_stat)
      || (last_dipsw != dipsw)
      || (last_dio_stat != dib_dio_stat)
      || (last_state != dib_state)
      || (last_err != dib_error)
      || (last_comm_stat != dib_comm_stat)){
         can_si20_flag = 1;
     }

    /* Check for messages to be sent.
     |
     | Since TX routines are not buffered, only attempt to
     | send when the TX logic is not already busy with another
     | message (can_tx_busy).  Only send one message at a time here.
     |
     */

    if(si20_dly > 0)
        si20_dly--;

    if(si30_dly > 0)
        si30_dly--;

    // Handle Periodic Packets
    if(can_si20_flag && !can_tx_busy && (si20_dly==0)){   /* every 50msec */
        can_send_si20();
        can_si20_flag = 0;
        si20_dly = (BYTE)config[CFG_CAN_SI20_TXDLY];   // delay at least 50ms before next send (avoid FIFO overrun in NetSim)
    }

    else if(can_si30_flag && !can_tx_busy && (si30_dly==0)){   /* every 100msec */
        can_send_si30();
        can_si30_flag = 0;
        si30_dly = (BYTE)config[CFG_CAN_SI30_TXDLY];   // delay at least 50ms before next send
    }
#endif  // SIB

#if (BOARD == ESM)
    /*
    | Process RX Obj 2 packets.
    */
    if(can_rx2_flag){
        /* decode packet from obj 2 */
        can_decode_tm1();
        can_rx2_cnt++;  /* count # of RX2 pkts */
        rx_pkt_cnt++;   /* count ALL RX pkts */
        can_rx2_flag = 0;
        can_rx2_timer = 0;
        if(!can_rx2_ok){
            can_rx2_ok = 1;  /* RX2 is active */
//            printf("\nTM1 OK");
        }
    }
    else {  /* no RX2 data */
        if(can_rx2_timer > 200){  /* 2.0 second */
            if(can_rx2_ok){
//                printf("\nTM1 timeout");
                tbl_estop = 0;
                sys_estop = 0;
            }
            can_rx2_ok = 0;
        }
    }

    if(can_rx3_flag){
        /* decode packet from obj 3 */
        can_decode_tm2();
        can_rx3_cnt++;  /* count # of RX3 pkts */
        rx_pkt_cnt++;   /* count ALL RX pkts */
        can_rx3_flag = 0;
        can_rx3_timer = 0;
        if(!can_rx3_ok){
            can_rx3_ok = 1;  /* RX3 is active */
//            printf("\nTM2 OK");
        }
    }
    else {  /* no RX3 data */
        if(can_rx3_timer > 200){  /* 2.0 second */
            if(can_rx3_ok){
//                printf("\nTM2 timeout");
                rme = 0;   
                tbl_es_1 = 0;
                tbl_es_2 = 0; 
            }
            can_rx3_ok = 0;
        }
    }

    if(can_rx4_flag){
        /* decode packet from obj 4 */
        /* Only need MEN in 0.7 */
        if(can_rx4_data[0] & 0x80)
            ac1_men = 1;
        else
            ac1_men = 0;
        can_rx4_cnt++;  /* count # of RX3 pkts */
        rx_pkt_cnt++;   /* count ALL RX pkts */
        can_rx4_flag = 0;
        can_rx4_timer = 0;
        if(!can_rx4_ok){
            can_rx4_ok = 1;  /* RX4 is active */
//            printf("\nAC1 OK");
        }
    }
    else {  /* no RX4 data */
        if(can_rx4_timer > 200){  /* 2.0 second */
            if(can_rx4_ok){
//                printf("\nAC1 timeout");
                ac1_men = 0;
            }
            can_rx4_ok = 0;
        }
    }

    /* Send Periodic Status Packet */
    if(can_tm7_flag && !can_tx_busy){
        can_send_tm7();
        can_tm7_flag = 0;
    }

#endif  // ESM

    /*
    |  Check that any pending TX is completed withing 10msec.
    |  - Otherwise abort and show message
    */
    if(can_tx_busy){
        if(can_tx_tmr > 10){  /* more than 10msec */
//            printf("\nCAN TX Busy Timeout");
            can_tx_busy = 0;
            can_tx_tmr = 0;
        }
    }


    if(can_timer >= 500){  /* every 500msec */
        can_timer = 0;
        /* Periodically check if CAN controller is in BUSOFF state.
         | Typically this occurs when there is nobody else on bus to talk to
         | or when a serious communication fault exists.  Our approach here
         | is to simply try again every 1/2 second.
         */
        SFRPAGE = CAN0_PAGE;   // CAN register page (0C)
        can_stat = CAN0STAT;  // (0C)
        if(can_stat & 0x80){  /* BOff? */
            // clear INIT and CCE bits, set IE
            CAN0CN = 0x02;   // (0C)
            if (!can_boff){
//                printf("\nBOFF, SR:%02bX", can_stat);
                can_boff = 1;
            }
            can_tx_busy = 0;
        }
        else {
            if(can_boff){
//                printf("\nBOFF cleared, SR:%02B", can_stat);
                can_boff = 0;
            }
        }
    }

}


/*
|--------------------------------------------------------------------------
|   CAN_TMR_TASK()  -  execute CAN tasks from timer IRQ
|
|   This routine is called each pass thru the 1.0msec timer IRQ to
|   process CAN tasks.
|
|   *** Caution ***
|   This routine executes under the timer interrupt thread, therefore
|   caution must be used.
|--------------------------------------------------------------------------
*/
void can_tmr_task(void){


#if (BOARD == SIB)
//    static BYTE xdata time_scaler;
    static WORD xdata si20_tmr;
    static WORD xdata si30_tmr;


    can_timer++;

    /* increment TX busy timer */
    if(can_tx_busy)
        can_tx_tmr++;

    if(can_rx2_timer != 0xFFFF)
        can_rx2_timer++;


    // Periodically trigger SI20 message  (50msec)
    si20_tmr++;
    if((config[CFG_CAN_SI20_TIM] != 0) && (config[CFG_CAN_SI20_TIM] == si20_tmr)){
        can_si20_flag = 1;   /* time to send packet */
        si20_tmr = 0;  /* restart sequence */
    }


    // Periodically trigger SI30 message  (1.0 sec)
    si30_tmr++;
    if((config[CFG_CAN_SI30_TIM] != 0) && (config[CFG_CAN_SI30_TIM] == si30_tmr)){
        can_si30_flag = 1;   /* time to send packet */
        si30_tmr = 0;  /* restart sequence */
    }

#elif  (BOARD == ESM)
    static BYTE time_scaler;

    can_timer++;
    can_rx2_timer++;
    can_rx3_timer++;
    can_rx4_timer++;

    /* increment TX busy timer */
    if(can_tx_busy)
        can_tx_tmr++;

    /* Decide when to send periodic packets  */
    time_scaler++;
    if(time_scaler >= 25){  /* every 250msec */
        can_tm7_flag = 1;   /* time to send TM7 packet */
        time_scaler = 0;  /* restart sequence */
    }
#endif // BOARD

}


/*
|--------------------------------------------------------------------------
| CAN_SET_RX_OBJ()  -  setup object for RX
|
| This routine will initialize a CAN message object for Receiving a
| particular ID message.   This routine should be called from the
| application program typically during initialization time to setup
| and configure message objects for receiving.
|
| Pass:
|     obj  - message object number (2..32)
|     id   - 11-bit ID value (0x000-0x7FF, 0xFFFF=disable)
|    mask  - 11-bit ID mask (1=must match, 0=ignore)
|            (each object has it's own ID mask)
|
| Notes:
|  1) Interface Register set #1 (IF1) are used here.
|  2) Only 11-bit ID's are used
|  3) RX objects do not currently support FIFO modes.
|--------------------------------------------------------------------------
*/
void can_set_rx_obj(
    BYTE  obj,       /* object #, 2..32 */
    WORD   id,       /* message ID,  0x000-0x7FF (0xFFFF = disable) */
    WORD mask        /* ID mask, 1=must match, 0=skip bit */
    )
{
//    printf("\nCAN_SET_RX_OBJ:%2bd, ID:%03X, Mask:%03X",
//        obj, id, mask);

    if(obj < 2 || obj > CAN_NUM_OBJ)  /* must be legal object # */
        return;

    SFRPAGE = CAN0_PAGE;   // CAN register page (0C)

    // CmdMask set to update: Wr+Mask+Arb+Control
    CAN0IF1CM = 0x00F0;     // (SFR16) Cmd Mask Reg 1

    // setup MASK regs with selected MASK
    CAN0IF1M1 = 0xFFFF;     // (SFR16) MASK1 = Msk15-0=1 (not used for 11-bit mode)
    CAN0IF1M2 = (mask << 2) | 0xC003;  // (SFR16) MASK2= Msk28-18=mask, MXtd=1, MDir=1, Msk17-16=1

    if(id == 0xFFFF){  /* disable? */

        // setup Arbitration regs with commanded ID
        CAN0IF1A1 = 0x0000;      // (SFR16) IF1ARB1: ID15-0 = 0x00
        CAN0IF1A2 = 0x0000;      // (SFR16) IF1ARB2: ID28-18=0x00, MsgVal=0

        // Setup control regs
        CAN0IF1MC = 0x0000;      // (SFR16) IF1MSGC: IE = 0

        // Transfer message to selected OBJ
        CAN0IF1CR = obj;     //(SFR16)
        // Note: busy poll probably not required since it is faster than we can loop..
        while (CAN0IF1CRH & 0x80) {}       // Poll on Busy bit

//        printf(" - Disabled ");
    }
    else {  /* normal */

        // setup Arbitration regs with commanded ID
        CAN0IF1A1 = 0x0000;      // (SFR16) IF1ARB1: ID15-0 = 0x00
        CAN0IF1A2 = (id << 2) | 0x8000;  // (SFR16) IF1ARB2: ID28-18=id, MsgVal=1, Dir=0 (RX)

        // Setup control regs
        CAN0IF1MC = 0x1480;      // (SFR16) IF1MSGC: UMask, RxIE, EoB, DLC=0 (don't care)

        // Transfer message to selected OBJ
        CAN0IF1CR = obj;    // (SFR16)
        // Note: busy poll probably not required since it is faster than we can loop..
        while (CAN0IF1CRH & 0x80) {}       // Poll on Busy bit

//        printf(" - Enabled ");
    }
}


/*
|--------------------------------------------------------------------------
| CAN_SET_TX_OBJ()  -  setup object for TX
|
| This routine will initialize a CAN message object for Transmitting.
| Currently only this routine is only used internally here and is not
| a public routine.
|
| Notes:
|  1) Interface Register set #1 (IF1) are used here.
|  2) DLC setup for 8 bytes (always)
|--------------------------------------------------------------------------
*/
static void can_set_tx_obj(
    BYTE  obj       /* object #, 1..32  */
    )
{

#if 0
    printf("\nCAN_SET_TX_OBJ: %bd", obj);
#endif

    SFRPAGE = CAN0_PAGE;   // CAN register page (0C)

    // set CmdMask to update: Wr+Mask+Arb+Cntrl (skip data)
    CAN0IF1CM = 0xF0;       // (SFR16) CMDMSK1 = update all values except data

    // setup MASK to all 1's (all bits must match)
    CAN0IF1M1 = 0xFFFF;      // (SFR16) Mask1: Msk15-0 = 1 (match all)
    CAN0IF1M2 = 0xFFFF;      // (SFR16) Mask2: Msk27-16 = 1, MXtd=1, MDir=1

    // setup Arbirtration Regs - ID don't matter here, so set to 0x000
    // ID will be updated later for each send
    CAN0IF1A1 = 0x0000;      // (SFR16) ARB1: ID15-0 = 0 (not used)
//    CAN0IF1A2 = 0xA000;      // (SFR16) ARB2: ID28-16 = 0, MsgVal=1, Xtd=0, Dir=1 (TX)
// don't set MsgVal to avoid sending bogus msg
    CAN0IF1A2 = 0x2000;      // (SFR16) ARB2: ID28-16 = 0, MsgVal=1, Xtd=0, Dir=1 (TX)

    // setup MsgControl regs for TX
    CAN0IF1MC = 0x1888;      // (SFR16) MsgCtrl: UMask=1, TxIE=1, EoB=1, DLC=8

    // skip data for now, will be updated each send...

    // Transfer to selected Message Object
    CAN0IF1CR = obj;    // (SFR16)
    // Note: busy poll probably not required since it is faster than we can loop..
    while (CAN0IF1CRH & 0x80) {}       // Poll on Busy bit

}

/*
|--------------------------------------------------------------------------
| CAN_SEND()  -   send CAN data message
|
| Called to send message through message object #1.
|
| Pass:   id            = 11-bit right justified ID (0x000-0x7FF)
|         can_tx_data[] = 8 data bytes to send
|
| Notes:
|   1)  Interface Registers set #1 (IF1) are used here for TX
|   2)  8 bytes are always sent (DLC=8 setup in can_set_tx_obj())
|   3)  These routines are not buffered.  Therefore only one TX
|       message can be active at one time.   Once a message is sent
|       using this routine, the TX logic is "busy" until the
|       CAN periperal responds that the message TX is successful.  At
|       that time the CAN_TX_BUSY flag will be cleared and we can
|       then accept a new message for sending via this routine.
|
|       *********************************************************
|       *** Always check that CAN_TX_BUSY is clear before     ***
|       *** calling this routine.                             ***
|       *********************************************************
|--------------------------------------------------------------------------
*/
void can_send(WORD id)
{

    if(can_tx_busy){
//        printf("\nCAN TX Overrun!");
        return;  //don't send
    }


//    if(config[CFG_DB_PRT] & DBPRT_RAWCAN_10){
//        printf("\nCAN TX [%3bu] ID:%03X", tx_pkt_cnt, id);
//        can_prt_dat(can_tx_data);
//    }



    can_tx_busy = 1;       // Will be cleared when TX complete in IRQ handler...
    can_tx_tmr = 0;
//    P1_6_BLIP = 1;

    SFRPAGE = CAN0_PAGE;   // CAN register page (0C)

    // CmdMask set to update: Wr+Arb+NewDat+DataA+DataB
    CAN0IF1CM = 0x00A7;    // (SFR16) CmdMskReg 1

    // setup Arbitration regs with commanded ID
    CAN0IF1A1 = 0x0000;      // (SFR16) IF1ARB1: ID15-0=0 (not used for 11-bit ID's)
    CAN0IF1A2 = (id << 2) | 0xA000;  // (SFR16) IF1ARB2: ID28-18=id, MsgVal=1, Dir=1

    // Copy data to send
    CAN0IF1DA1L = can_tx_data[0];
    CAN0IF1DA1H = can_tx_data[1];
    CAN0IF1DA2L = can_tx_data[2];
    CAN0IF1DA2H = can_tx_data[3];
    CAN0IF1DB1L = can_tx_data[4];
    CAN0IF1DB1H = can_tx_data[5];
    CAN0IF1DB2L = can_tx_data[6];
    CAN0IF1DB2H = can_tx_data[7];

    // Transfer message
    CAN0IF1CR = 1;    // (SFR16) send via OBJ #1
    // Note: busy poll probably not required since it is faster than we can loop..
    while (CAN0IF1CRH & 0x80) {}       // Poll on Busy bit

}



/*
|----------------------------------------------------------------------------
|   CAN_SHOW_STAT()   -   show CAN debug status data
|
|   This routine can be called by the applications debug routines
|   to dump the status of the CAN periperal on the debug port.   Each
|   message object configured will also be shown.
|--------------------------------------------------------------------------
*/
#if 0
void can_show_stat(void)
{
    BYTE i, j;
    WORD arb;
    WORD mask;
    WORD ctrl;
    BYTE rxcnt;


    SFRPAGE = CAN0_PAGE;   // CAN register page (0C)
    i = CAN0CN;

    printf("\n** CAN Status ** ");
    printf("\nCANSTA:%02bX CANCN:%02bX rx_pkt_cnt:%3bu tx_pkt_cnt:%3bu ovrrun:%bu txbsy:%bd",
        can_stat, i, rx_pkt_cnt, tx_pkt_cnt, can_overrun_cnt, (BYTE)can_tx_busy);
    printf("\nLerr: %bd  Ecnt:%bd  Boff:%bd  StCnt:%bd  Tmr:%bu",
        can_lerr, can_ecnt, (BYTE)can_boff, can_stat_cnt, can_timer);

    /* show any configured message object */
    for(i=1; i<=CAN_NUM_OBJ; i++){

        SFRPAGE = CAN0_PAGE;   // CAN register page (0C)

        // read back message object
        CAN0IF1CM = 0x0073;  // (SFR16) CmdMsk1: Rd+Mask+Arb+Ctrl+DataA+DataB
        CAN0IF1CR = i;       // (SFR16) request Obj I

        // Note: busy poll probably not required since it is faster than we can loop..
        while (CAN0IF1CRH & 0x80) {}       // Poll on Busy bit


        arb = CAN0IF1A2;  // (SFR16) ID
        if(arb & 0x8000){  /* MsgVal? */

            SFRPAGE = CAN0_PAGE;   // CAN register page (1) (printf hacks this below)
            mask = CAN0IF1M2;

            ctrl = CAN0IF1MC;  // (SFR16) msg ctrl
            can_tx_data[0] = CAN0IF1DA1L;
            can_tx_data[1] = CAN0IF1DA1H;
            can_tx_data[2] = CAN0IF1DA2L;
            can_tx_data[3] = CAN0IF1DA2H;
            can_tx_data[4] = CAN0IF1DB1L;
            can_tx_data[5] = CAN0IF1DB1H;
            can_tx_data[6] = CAN0IF1DB2L;
            can_tx_data[7] = CAN0IF1DB2H;

            // Print values (note SFRPAGE is reset by printf)
            printf("\nmsg:%2bd id:%03X", i, (arb >> 2) & 0x7FF);
            if(arb & 0x2000)
               printf(" TX");
            else
               printf(" RX");
            printf(" Msk:%03X", (mask >> 2) & 0x7FF);
            printf(" Mctrl:%04X", ctrl);
            for(j=0; j<8; j++){  /* 8 data bytes */
                printf(" %02bX", can_tx_data[j]);
            }

            if(i >= 2){
                if(i==2)
                    rxcnt = can_rx2_cnt;
#if CAN_NUM_OBJ >= 3
                else if(i==3)
                    rxcnt = can_rx3_cnt;
#endif
#if CAN_NUM_OBJ >= 4
                else if(i==4)
                    rxcnt = can_rx4_cnt;
#endif
#if CAN_NUM_OBJ >= 5
                else if(i==5)
                    rxcnt = can_rx5_cnt;
#endif
#if CAN_NUM_OBJ >= 6
                else if(i==6)
                    rxcnt = can_rx6_cnt;
#endif
#if CAN_NUM_OBJ >= 7
                else if(i==7)
                    rxcnt = can_rx7_cnt;
#endif
#if CAN_NUM_OBJ >= 8
                else if(i==8)
                    rxcnt = can_rx8_cnt;
#endif
#if CAN_NUM_OBJ >= 9
                else if(i==9)
                    rxcnt = can_rx9_cnt;
#endif
#if CAN_NUM_OBJ >= 10
                else if(i==10)
                    rxcnt = can_rx10_cnt;
#endif
#if CAN_NUM_OBJ >= 11
                else if(i==11)
                    rxcnt = can_rx11_cnt;
#endif
#if CAN_NUM_OBJ >= 12
                else if(i==12)
                    rxcnt = can_rx12_cnt;
#endif
#if CAN_NUM_OBJ >= 13
                else if(i==13)
                    rxcnt = can_rx13_cnt;
#endif
#if CAN_NUM_OBJ >= 14
                else if(i==14)
                    rxcnt = can_rx14_cnt;
#endif
                printf("  RX_CNT:%bu", rxcnt);
            }
        }
        else{
            printf("\nMsg:%2bd arb:%04X", i, arb);
        }
    }
    printf("\n");

}
#endif

/*
|--------------------------------------------------------------------------
| CAN_INT_HDL()  -  CAN interrupt handler
|
| CAN interrupt service routine.
|
| This routine is executed whenever the CAN periperal completes a TX
| or RX, or an error is detected.
|
| For RX events, the data is copied into a buffer assigned to each
| object and a ready flag is set.  The application program must poll these
| flags and process the data as required.
|
| For TX events, the TX_BUSY_FLAG is cleared, making way for the next
| message to be sent.
|
| For status errors, - these are not handled yet.
|
| Notes:
|   1)  Interface Registers #2 (IF2) are used here to avoid conflicts with
|       main application thread with uses IF1 registers.
|
|-------------------------------------------------------------------------
*/
void can_int_hdl(void) interrupt 16
{
    BYTE intid;
    BYTE statint;
    WORD id;

//    P1_6_BLIP = 1;
//    P1_5_BLIP = 1;

    SFRPAGE = CAN0_PAGE;   // CAN register page (0C)
    // Note SFRPAGE is restored automatically by SFR stack logic,
    // so don't need to save..

    while(1){  /* process all available interrupt sources.. */

        // Read Interrupt Registers and decide what source of IRQ is
        statint = CAN0IIDH;    // 0x80 indicates a Status Register interrupt
        intid = CAN0IIDL;      // Object # which caused interrupt (1..32)
        if(statint){    // 0x80 means status interrupt
            /* handle status Interrupt... */
            /* nothing to do right now except read status */
            can_stat = CAN0STAT;
            if(can_stat & 0x07){
                can_lerr = can_stat & 0x07;
                can_ecnt++;
            }
            can_stat_cnt++;   /* number of status interrupts (debug) */
        }
        else if(intid){  /* process Message Object Interrupt */

            // For all message objects (both RX & TX), transfer
            // message object to IF2 (Read), and ClrPndInt.
            CAN0IF2CM = 0x002F;  // Rd+Arb+ClrIntPnd+ClrNewDat+DataA+DataB

            CAN0IF2CR = intid;   // get data for selected object
            // Note: busy poll probably not required since it is faster than we can loop..
            while (CAN0IF2CRH & 0x80) {}       // Poll on Busy bit

            // for RX obj's fetch ID of message actually received
            id = CAN0IF2A2;
            id = (id >> 2) & 0x7FF;

            switch(intid){
                case 1:   /* TX object */
//                    tx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    tx_pkt_cnt++;               /* count # of successful TX's for debug */
                    can_tx_busy = 0;            /* TX complete - OK for next */
//                    P1_6_BLIP = 0;
                    break;

#if CAN_NUM_OBJ >= 2
                case 2:   /* RX object */
                    can_rx2_data[0] = CAN0IF2DA1L;
                    can_rx2_data[1] = CAN0IF2DA1H;
                    can_rx2_data[2] = CAN0IF2DA2L;
                    can_rx2_data[3] = CAN0IF2DA2H;
                    can_rx2_data[4] = CAN0IF2DB1L;
                    can_rx2_data[5] = CAN0IF2DB1H;
                    can_rx2_data[6] = CAN0IF2DB2L;
                    can_rx2_data[7] = CAN0IF2DB2H;

                    can_rx2_data[8] = LOWBYTE(id);
                    can_rx2_data[9] = HIGHBYTE(id);
                    if(can_rx2_flag) { // already set indicates an overrun
                        can_overrun_cnt++;
                        can_overrun_id = id;
                        if((BYTE)config[CFG_ERR_ENB] & ERR_CAN_ENB)
                            dib_set_error(DIB_CANOVR_ERR);
                    }
                    can_rx2_flag = 1;         /* set New_Msg */
//                    rx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    rx_pkt_cnt++;   /* count ALL RX pkts */
                    can_rx2_cnt++;
                    break;
#endif

#if CAN_NUM_OBJ >= 3
                case 3:   /* RX object */
                    can_rx3_data[0] = CAN0IF2DA1L;
                    can_rx3_data[1] = CAN0IF2DA1H;
                    can_rx3_data[2] = CAN0IF2DA2L;
                    can_rx3_data[3] = CAN0IF2DA2H;
                    can_rx3_data[4] = CAN0IF2DB1L;
                    can_rx3_data[5] = CAN0IF2DB1H;
                    can_rx3_data[6] = CAN0IF2DB2L;
                    can_rx3_data[7] = CAN0IF2DB2H;
                    can_rx3_data[8] = LOWBYTE(id);
                    can_rx3_data[9] = HIGHBYTE(id);
                    if(can_rx3_flag) { // already set indicates an overrun
                        can_overrun_cnt++;
                        can_overrun_id = id;
                        if((BYTE)config[CFG_ERR_ENB] & ERR_CAN_ENB)
                            dib_set_error(DIB_CANOVR_ERR);
                    }
                    can_rx3_flag = 1;         /* set New_Msg */
//                    rx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    rx_pkt_cnt++;   /* count ALL RX pkts */
                    can_rx3_cnt++;
                    break;
#endif

#if CAN_NUM_OBJ >= 4
                case 4:   /* RX object */
                    can_rx4_data[0] = CAN0IF2DA1L;
                    can_rx4_data[1] = CAN0IF2DA1H;
                    can_rx4_data[2] = CAN0IF2DA2L;
                    can_rx4_data[3] = CAN0IF2DA2H;
                    can_rx4_data[4] = CAN0IF2DB1L;
                    can_rx4_data[5] = CAN0IF2DB1H;
                    can_rx4_data[6] = CAN0IF2DB2L;
                    can_rx4_data[7] = CAN0IF2DB2H;
                    can_rx4_data[8] = LOWBYTE(id);
                    can_rx4_data[9] = HIGHBYTE(id);
                    if(can_rx4_flag) {  // already set indicates an overrun
                        can_overrun_cnt++;
                        can_overrun_id = id;
                        if((BYTE)config[CFG_ERR_ENB] & ERR_CAN_ENB)
                            dib_set_error(DIB_CANOVR_ERR);
                    }
                    can_rx4_flag = 1;         /* set New_Msg */
//                    rx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    rx_pkt_cnt++;   /* count ALL RX pkts */
                    can_rx4_cnt++;
                    break;
#endif

#if CAN_NUM_OBJ >= 5
                case 5:   /* RX object */
                    can_rx5_data[0] = CAN0IF2DA1L;
                    can_rx5_data[1] = CAN0IF2DA1H;
                    can_rx5_data[2] = CAN0IF2DA2L;
                    can_rx5_data[3] = CAN0IF2DA2H;
                    can_rx5_data[4] = CAN0IF2DB1L;
                    can_rx5_data[5] = CAN0IF2DB1H;
                    can_rx5_data[6] = CAN0IF2DB2L;
                    can_rx5_data[7] = CAN0IF2DB2H;
                    can_rx5_data[8] = LOWBYTE(id);
                    can_rx5_data[9] = HIGHBYTE(id);
                    if(can_rx5_flag) { // already set indicates an overrun
                        can_overrun_cnt++;
                        can_overrun_id = id;
                        if((BYTE)config[CFG_ERR_ENB] & ERR_CAN_ENB)
                            dib_set_error(DIB_CANOVR_ERR);
                    }
                    can_rx5_flag = 1;         /* set New_Msg */
//                    rx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    rx_pkt_cnt++;   /* count ALL RX pkts */
                    can_rx5_cnt++;
                    break;
#endif

#if CAN_NUM_OBJ >= 6
                case 6:   /* RX object */
                    can_rx6_data[0] = CAN0IF2DA1L;
                    can_rx6_data[1] = CAN0IF2DA1H;
                    can_rx6_data[2] = CAN0IF2DA2L;
                    can_rx6_data[3] = CAN0IF2DA2H;
                    can_rx6_data[4] = CAN0IF2DB1L;
                    can_rx6_data[5] = CAN0IF2DB1H;
                    can_rx6_data[6] = CAN0IF2DB2L;
                    can_rx6_data[7] = CAN0IF2DB2H;
                    can_rx6_data[8] = LOWBYTE(id);
                    can_rx6_data[9] = HIGHBYTE(id);
                    if(can_rx6_flag) {  // already set indicates an overrun
                        can_overrun_cnt++;
                        can_overrun_id = id;
                        if((BYTE)config[CFG_ERR_ENB] & ERR_CAN_ENB)
                            dib_set_error(DIB_CANOVR_ERR);
_error(DIB_CANOVR_ERR);
                    }
                    can_rx6_flag = 1;         /* set New_Msg */
//                    rx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    rx_pkt_cnt++;   /* count ALL RX pkts */
                    can_rx6_cnt++;
                    break;
#endif

#if CAN_NUM_OBJ >= 7
                case 7:   /* RX object */
                    can_rx7_data[0] = CAN0IF2DA1L;
                    can_rx7_data[1] = CAN0IF2DA1H;
                    can_rx7_data[2] = CAN0IF2DA2L;
                    can_rx7_data[3] = CAN0IF2DA2H;
                    can_rx7_data[4] = CAN0IF2DB1L;
                    can_rx7_data[5] = CAN0IF2DB1H;
                    can_rx7_data[6] = CAN0IF2DB2L;
                    can_rx7_data[7] = CAN0IF2DB2H;
                    can_rx7_data[8] = LOWBYTE(id);
                    can_rx7_data[9] = HIGHBYTE(id);
                    if(can_rx7_flag) { // already set indicates an overrun
                        can_overrun_cnt++;
                        can_overrun_id = id;
                        if((BYTE)config[CFG_ERR_ENB] & ERR_CAN_ENB)
                            dib_set_error(DIB_CANOVR_ERR);
                    }
                    can_rx7_flag = 1;         /* set New_Msg */
//                    rx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    rx_pkt_cnt++;   /* count ALL RX pkts */
                    can_rx7_cnt++;
                    break;
#endif

#if CAN_NUM_OBJ >= 8
                case 8:   /* RX object */
                    can_rx8_data[0] = CAN0IF2DA1L;
                    can_rx8_data[1] = CAN0IF2DA1H;
                    can_rx8_data[2] = CAN0IF2DA2L;
                    can_rx8_data[3] = CAN0IF2DA2H;
                    can_rx8_data[4] = CAN0IF2DB1L;
                    can_rx8_data[5] = CAN0IF2DB1H;
                    can_rx8_data[6] = CAN0IF2DB2L;
                    can_rx8_data[7] = CAN0IF2DB2H;
                    can_rx8_data[8] = LOWBYTE(id);
                    can_rx8_data[9] = HIGHBYTE(id);
                    if(can_rx8_flag) { // already set indicates an overrun
                        can_overrun_cnt++;
                        can_overrun_id = id;
                        if((BYTE)config[CFG_ERR_ENB] & ERR_CAN_ENB)
                            dib_set_error(DIB_CANOVR_ERR);
                    }
                    can_rx8_flag = 1;         /* set New_Msg */
//                    rx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    rx_pkt_cnt++;   /* count ALL RX pkts */
                    can_rx8_cnt++;
                    break;
#endif

#if CAN_NUM_OBJ >= 9
                case 9:   /* RX object */
                    can_rx9_data[0] = CAN0IF2DA1L;
                    can_rx9_data[1] = CAN0IF2DA1H;
                    can_rx9_data[2] = CAN0IF2DA2L;
                    can_rx9_data[3] = CAN0IF2DA2H;
                    can_rx9_data[4] = CAN0IF2DB1L;
                    can_rx9_data[5] = CAN0IF2DB1H;
                    can_rx9_data[6] = CAN0IF2DB2L;
                    can_rx9_data[7] = CAN0IF2DB2H;
                    can_rx9_data[8] = LOWBYTE(id);
                    can_rx9_data[9] = HIGHBYTE(id);
                    if(can_rx9_flag)  { // already set indicates an overrun
                        can_overrun_cnt++;
                        can_overrun_id = id;
                        if((BYTE)config[CFG_ERR_ENB] & ERR_CAN_ENB)
                            dib_set_error(DIB_CANOVR_ERR);
                    }
                    can_rx9_flag = 1;         /* set New_Msg */
//                    rx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    rx_pkt_cnt++;   /* count ALL RX pkts */
                    can_rx9_cnt++;
                    break;
#endif

#if CAN_NUM_OBJ >= 10
                case 10:   /* RX object */
                    can_rx10_data[0] = CAN0IF2DA1L;
                    can_rx10_data[1] = CAN0IF2DA1H;
                    can_rx10_data[2] = CAN0IF2DA2L;
                    can_rx10_data[3] = CAN0IF2DA2H;
                    can_rx10_data[4] = CAN0IF2DB1L;
                    can_rx10_data[5] = CAN0IF2DB1H;
                    can_rx10_data[6] = CAN0IF2DB2L;
                    can_rx10_data[7] = CAN0IF2DB2H;
                    can_rx10_data[8] = LOWBYTE(id);
                    can_rx10_data[9] = HIGHBYTE(id);
                    if(can_rx10_flag) {  // already set indicates an overrun
                        can_overrun_cnt++;
                        can_overrun_id = id;
                        if((BYTE)config[CFG_ERR_ENB] & ERR_CAN_ENB)
                            dib_set_error(DIB_CANOVR_ERR);
                    }
                    can_rx10_flag = 1;         /* set New_Msg */
//                    rx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    rx_pkt_cnt++;   /* count ALL RX pkts */
                    can_rx10_cnt++;
                    break;
#endif

#if CAN_NUM_OBJ >= 11
                case 11:   /* RX object */
                    can_rx11_data[0] = CAN0IF2DA1L;
                    can_rx11_data[1] = CAN0IF2DA1H;
                    can_rx11_data[2] = CAN0IF2DA2L;
                    can_rx11_data[3] = CAN0IF2DA2H;
                    can_rx11_data[4] = CAN0IF2DB1L;
                    can_rx11_data[5] = CAN0IF2DB1H;
                    can_rx11_data[6] = CAN0IF2DB2L;
                    can_rx11_data[7] = CAN0IF2DB2H;
                    can_rx11_data[8] = LOWBYTE(id);
                    can_rx11_data[9] = HIGHBYTE(id);
                    if(can_rx11_flag) { // already set indicates an overrun
                        can_overrun_cnt++;
                        can_overrun_id = id;
                        if((BYTE)config[CFG_ERR_ENB] & ERR_CAN_ENB)
                            dib_set_error(DIB_CANOVR_ERR);
                    }
                    can_rx11_flag = 1;         /* set New_Msg */
//                    rx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    rx_pkt_cnt++;   /* count ALL RX pkts */
                    can_rx11_cnt++;
                    break;
#endif

#if CAN_NUM_OBJ >= 12
                case 12:   /* RX object */
                    can_rx12_data[0] = CAN0IF2DA1L;
                    can_rx12_data[1] = CAN0IF2DA1H;
                    can_rx12_data[2] = CAN0IF2DA2L;
                    can_rx12_data[3] = CAN0IF2DA2H;
                    can_rx12_data[4] = CAN0IF2DB1L;
                    can_rx12_data[5] = CAN0IF2DB1H;
                    can_rx12_data[6] = CAN0IF2DB2L;
                    can_rx12_data[7] = CAN0IF2DB2H;
                    can_rx12_data[8] = LOWBYTE(id);
                    can_rx12_data[9] = HIGHBYTE(id);
                    if(can_rx12_flag) {  // already set indicates an overrun
                        can_overrun_cnt++;
                        can_overrun_id = id;
                        if((BYTE)config[CFG_ERR_ENB] & ERR_CAN_ENB)
                            dib_set_error(DIB_CANOVR_ERR);
                    }
                    can_rx12_flag = 1;         /* set New_Msg */
//                    rx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    rx_pkt_cnt++;   /* count ALL RX pkts */
                    can_rx12_cnt++;
                    break;
#endif

#if CAN_NUM_OBJ >= 13
                case 13:   /* RX object */
                    can_rx13_data[0] = CAN0IF2DA1L;
                    can_rx13_data[1] = CAN0IF2DA1H;
                    can_rx13_data[2] = CAN0IF2DA2L;
                    can_rx13_data[3] = CAN0IF2DA2H;
                    can_rx13_data[4] = CAN0IF2DB1L;
                    can_rx13_data[5] = CAN0IF2DB1H;
                    can_rx13_data[6] = CAN0IF2DB2L;
                    can_rx13_data[7] = CAN0IF2DB2H;
                    can_rx13_data[8] = LOWBYTE(id);
                    can_rx13_data[9] = HIGHBYTE(id);
                    if(can_rx13_flag) {  // already set indicates an overrun
                        can_overrun_cnt++;
                        can_overrun_id = id;
                        if((BYTE)config[CFG_ERR_ENB] & ERR_CAN_ENB)
                            dib_set_error(DIB_CANOVR_ERR);
                    }
                    can_rx13_flag = 1;         /* set New_Msg */
//                    rx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    rx_pkt_cnt++;   /* count ALL RX pkts */
                    can_rx13_cnt++;
                    break;
#endif
#if CAN_NUM_OBJ >= 14
                case 14:   /* RX object */
                    can_rx14_data[0] = CAN0IF2DA1L;
                    can_rx14_data[1] = CAN0IF2DA1H;
                    can_rx14_data[2] = CAN0IF2DA2L;
                    can_rx14_data[3] = CAN0IF2DA2H;
                    can_rx14_data[4] = CAN0IF2DB1L;
                    can_rx14_data[5] = CAN0IF2DB1H;
                    can_rx14_data[6] = CAN0IF2DB2L;
                    can_rx14_data[7] = CAN0IF2DB2H;
                    can_rx14_data[8] = LOWBYTE(id);
                    can_rx14_data[9] = HIGHBYTE(id);
                    if(can_rx14_flag)  { // already set indicates an overrun
                        can_overrun_cnt++;
                        can_overrun_id = id;
                        if((BYTE)config[CFG_ERR_ENB] & ERR_CAN_ENB)
                            dib_set_error(DIB_CANOVR_ERR);
                    }
                    can_rx14_flag = 1;         /* set New_Msg */
//                    rx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    rx_pkt_cnt++;   /* count ALL RX pkts */
                    can_rx14_cnt++;
                    break;
#endif
#if CAN_NUM_OBJ >= 15
                case 15:   /* RX object */
                    can_rx15_data[0] = CAN0IF2DA1L;
                    can_rx15_data[1] = CAN0IF2DA1H;
                    can_rx15_data[2] = CAN0IF2DA2L;
                    can_rx15_data[3] = CAN0IF2DA2H;
                    can_rx15_data[4] = CAN0IF2DB1L;
                    can_rx15_data[5] = CAN0IF2DB1H;
                    can_rx15_data[6] = CAN0IF2DB2L;
                    can_rx15_data[7] = CAN0IF2DB2H;
                    can_rx15_data[8] = LOWBYTE(id);
                    can_rx15_data[9] = HIGHBYTE(id);
                    if(can_rx15_flag) { // already set indicates an overrun
                        can_overrun_cnt++;
                        can_overrun_id = id;
                        if((BYTE)config[CFG_ERR_ENB] & ERR_CAN_ENB)
                            dib_set_error(DIB_CANOVR_ERR);
                    }
                    can_rx15_flag = 1;         /* set New_Msg */
//                    rx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    rx_pkt_cnt++;   /* count ALL RX pkts */
                    can_rx15_cnt++;
                    break;
#endif
#if CAN_NUM_OBJ >= 16
                case 16:   /* RX object */
                    can_rx16_data[0] = CAN0IF2DA1L;
                    can_rx16_data[1] = CAN0IF2DA1H;
                    can_rx16_data[2] = CAN0IF2DA2L;
                    can_rx16_data[3] = CAN0IF2DA2H;
                    can_rx16_data[4] = CAN0IF2DB1L;
                    can_rx16_data[5] = CAN0IF2DB1H;
                    can_rx16_data[6] = CAN0IF2DB2L;
                    can_rx16_data[7] = CAN0IF2DB2H;
                    can_rx16_data[8] = LOWBYTE(id);
                    can_rx16_data[9] = HIGHBYTE(id);
                    if(can_rx16_flag) { // already set indicates an overrun
                        can_overrun_cnt++;
                        can_overrun_id = id;
                        if((BYTE)config[CFG_ERR_ENB] & ERR_CAN_ENB)
                            dib_set_error(DIB_CANOVR_ERR);
                    }
                    can_rx16_flag = 1;         /* set New_Msg */
//                    rx_led_cnt = 1;             /* LED turns on for about 1*10msec */
                    rx_pkt_cnt++;   /* count ALL RX pkts */
                    can_rx16_cnt++;
                    break;
#endif

            }
        }
        else{  /* no more interrupts to service */
            break;
        }
    }


//    P1_5_BLIP = 0;
//    P1_6_BLIP = 0;
}


/*
|-----------------------------------------------------
|  CAN_PRT_DAT() - print 8 data bytes
|-----------------------------------------------------
*/
#if 0
void can_prt_dat(BYTE buf[])
{
    BYTE i;

    for(i=0;i<8;i++)
        printf(" %02bX", buf[i]);

}
#endif


#if (BOARD == SIB)

/*
|---------------------------------------------------------------
|  CAN_SEND_SI20()  -  Format and send SI20 status pkt
|
|  This routine will format and send the SI20 status packet
|
|  SI20 summary:
|    Byte 0: SIM node
|    Byte 1: ESL Status
|    Byte 2: DIPSW/DIB State
|    Byte 3: DIO Status
|    Byte 4: DIB Error
|    Byte 5: Comm Status
|    Byte 6: <spare>
|    Byte 7: <spare>
|
|
|  SI20 packet format:
|    Byte 0: SIB Node Number
|         bits 0.3-0.0:  SIM Node #0-15
|
|         bit 0.4 [0x10] = <RESV>
|         bit 0.5 [0x20] = <RESV>
|         bit 0.6 [0x40] = <RESV>
|         bit 0.7 [0x80] = <RESV>
|
|    Byte 1: ES / Lock Status
|         bit 1.0 [0x01] = LOOP_LOCK, state of Lock continuity loop, 0=Loop Open (not connected), 1=Loop Closed (device connected)
|         bit 1.1 [0x02] = DEV_LOCK, state of System Lock at device, 0=UnLock, 1=Lock
|         bit 1.2 [0x04] = LOC_LOCK, state of Local Lock from device, 0=UnLock, 1=Lock
|         bit 1.3 [0x08] = SYS_LOCK, state of System Lock going to device, 0=UnLock, 1=Lock
|         bit 1.4 [0x10] = LOOP_ES, state of ES continuity loop, 0=Loop Open (not connected), 1=Loop closed (device connected)
|         bit 1.5 [0x20] = DEV_ES, state of ES at device, 0=Run (relay on), 1=Stop (relay off)
|         bit 1.6 [0x40] = LOC_ES, state of Local ES input from device, 0=Run (+24V present), 1=Stop
|         bit 1.7 [0x80] = SYS_ES, state of ES output to device, 0=Run (+24V present), 1=Stop
|
|    Byte 2: DIPSW
|         bit 2.0 [0x01] = DIPSW #1, Debug Baud: 0=19200, 1=115200
|         bit 2.1 [0x02] = DIPSW #2,
|         bit 2.2 [0x04] = DIPSW #3, <reserved>
|         bit 2.3 [0x08] = DIPSW #4, BOOT: 0=Normal, 1=Stop in Boot
|
|         bit 2.4 [0x10] = DIB State, bit 0
|         bit 2.5 [0x20] = DIB State, bit 1
|         bit 2.6 [0x40] = DIB State, bit 2
|         bit 2.7 [0x80] = DIB State, bit 3
|                            0 = INIT_ST
|                            1 = NOTRDY_ST
|                            2 = LOCK_ST
|                            3 = UNLOCK_ST
|
|    Byte 3: Digital I/O Status
|         bit 3.0 [0x01] = DIN 1, 0=Off (low), 1=On (high)
|         bit 3.1 [0x02] = DIn 2, 0=Off (low), 1=On (high)
|         bit 3.2 [0x04] = DIn 3, 0=Off (low), 1=On (high)
|         bit 3.3 [0x08] = DIn 4, 0=Off (low), 1=On (high)
|         bit 3.4 [0x10] = DOut 1, 0=Off (high), 1=On (low)
|         bit 3.5 [0x20] = DOut 2, 0=Off (high), 1=On (low)
|         bit 3.6 [0x40] = DOut 3, 0=Off (high), 1=On (low)
|         bit 3.7 [0x80] = DOut 4, 0=Off (high), 1=On (low)
|
|    Byte 4: DIB Error
|            0 = DIB_NO_ERROR
|            1 = DIB_CFG_CRC_ERROR
|            2 = DIB_CFG_DEF_ERR
|            3 = Comm CRC error
|            4 = Comm Bad Command error
|            5 = Comm Bad Length error
|            6 = Comm FIFO overrun error
|            7 = Comm Timeout error
|            8 = Not Ready in RUN error
|            9 = EStop Cable Unplugged
|            10 = Lock Cable Unplugged
|            11 = Sys EStop Status Error
|            12 = Sys Lock Status Error
|            13 = CAN RX overrun error  (SIM ONLY)
|
|    Byte 5:  Comm Status
|         bit 5.0 [0x01] = COMM_OK, 1=Comm is active, 0=Comm is Idle (timeout)
|         bit 5.1 [0x02] = COMM_ID, 1=ID data was sent
|         bit 5.2 [0x04] = COMM_CFG, 1=ID data was sent
|         bit 5.3 [0x08] = <RESV>
|         bit 5.4 [0x10] = COMM_ENB, 1=Comm is enabled, 0=Comm is disabled
|         bit 5.5 [0x20] = RST_CMD, 1=Reset Cmd is ON
|         bit 5.6 [0x40] = Reset Occurred, 1=DIB Reset Occurred since last clear cmd
|         bit 5.7 [0x80] = Comm Timout Occurred, 1=Timeout occurred since last clear cmd
|
|    Byte 6:  <RESV>
|    Byte 7:  <RESV>
|
|---------------------------------------------------------------
*/
void can_send_si20(void)
{

    //
    //  Track any Status Changes (for auto sending)
    //
    last_esl_stat = dib_esl_stat;
    last_dipsw = dipsw;
    last_dio_stat = dib_dio_stat;
    last_state = dib_state;
    last_err = dib_error;
    last_comm_stat =dib_comm_stat;


    can_tx_data[0] = (BYTE)config[CFG_SIB_NODE] & 0x0F;
    can_tx_data[1] = last_esl_stat;
    can_tx_data[2] = last_dipsw & 0x0F | ((last_state & 0x0F) << 4);
    can_tx_data[3] = last_dio_stat;
    can_tx_data[4] = last_err;
    can_tx_data[5] = last_comm_stat;
    if(comm_enb)
        can_tx_data[5] |= 0x10;  // Comm is Enabled
    if(can_rst_flg)
        can_tx_data[5] |= 0x20;  // Reset Cmd is active
    can_tx_data[6] = 0;
    can_tx_data[7] = 0;

    can_send(can_stat_tx_id);   // SI20 - SI2F
}



/*
|---------------------------------------------------------------
|  CAN_SEND_SI30()  -  Format and send SI30 Verson pkt
|
|  This routine will format and send the SI30 Version packet
|
|  SI30 summary:
|    Byte 0:  Minor Rev
|    Byte 1:  Major Rev
|    Byte 2:  YMD, LSB
|    Byte 3:  YMD, MSB
|    Byte 4:  SERNO, LSB
|    Byte 5:  SERNO, MSB
|    Byte 6:  Resv
|    Byte 7:  Resv
|
|  SI30 packet format:
|    Byte 0:  Minor Rev Code: 8-Bit Integer YY:0-99
|             where version of format: X.YY
|    Byte 1:  Major Rev Code
|             bits 1.3-1.0:  Major Revision Code: X=0-9
|             bits 1.7-1.4:  Reserved
|
|    Byte 2:  YMD, LSB
|    Byte 3:  YMD, MSB
|             bits 2.4-2.0:  Day of Month: 1-31
|             bits 3.0-2.5:  Month: 1-12
|             bits 3.7-3.1:  Year of Century: 0-127
|                            Base Year 2000
|
|    Byte 4:  Device Serial Number, LSB
|    Byte 5:  Device Serial Numbmer, MSB
|              16-bit integer 0-65535
|    Byte 6:  Reserved
|    Byte 7:  Reserved
|---------------------------------------------------------------
*/
void can_send_si30(void)
{


    can_tx_data[0] = App_Version_Minor;
    can_tx_data[1] = App_Version_Major & 0x0F;
    can_tx_data[2] = (App_Version_Day & 0x1F)
                      + ((App_Version_Month & 0x07)<<5);
    can_tx_data[3] = ((App_Version_Month & 0x08)>>3)
                      + ((App_Version_Year & 0x7F)<<1);
    can_tx_data[4] = LOWBYTE(config[CFG_SERNO]);
    can_tx_data[5] = HIGHBYTE(config[CFG_SERNO]);
    can_tx_data[6] = 0;
    can_tx_data[7] = 0;

    can_send(can_vers_tx_id);

}


/*
|-----------------------------------------------------------
|  CAN_decode_ns2() - decode and process received NS2 msg
|
|  The NetSIM modules sends the NS2/NS3/NS4/NS5 msgs
|  to DIBs to control the simulated states.
|
|  One message handles four SIBs.
|  Four messages total handle all 16 SIBS.
|
|  Here we exact the data for "OUR" channel and process.
|
|  NS2 summary:
|    Byte 0:  CH0 ES/Lock Cmd
|    Byte 1:  CH0 DIN cmd
|    Byte 2:  CH1 ES/Lock Cmd
|    Byte 3:  CH1 DIN cmd
|    Byte 4:  CH2 ES/Lock Cmd
|    Byte 5:  CH2 DIN cmd
|    Byte 6:  CH3 ES/Lock Cmd
|    Byte 7:  CH3 DIN cmd
|
|
|  NS2 packet format:
|    Byte 0:  Ch0 ES/Lock Cmd
|         bit 0.0 [0x01] = LOOP_LOCK, sim cmd Lock continuity loop, 0=Loop Open (not connected), 1=Loop Closed (device connected)
|         bit 0.1 [0x02] = DEV_LOCK, sim cmd System Lock at device, 0=UnLock, 1=Lock
|         bit 0.2 [0x04] = LOC_LOCK, sim cmd state of Local Lock from device, 0=UnLock, 1=Lock
|         bit 0.3 [0x08] =
|         bit 0.4 [0x10] = LOOP_ES, sim cmd ES continuity loop, 0=Loop Open (not connected), 1=Loop closed (device connected)
|         bit 0.5 [0x20] = DEV_ES, sim cmd ES at device, 0=Run (relay on), 1=Stop (relay off)
|         bit 0.6 [0x40] = LOC_ES, sim cmd Local ES input from device, 0=Run (+24V present), 1=Stop
|         bit 0.7 [0x80] =
|
|    Byte 1: Ch0 Digital In Cmd
|         bit 1.0 [0x01] = sim cmd DIn 1, 0=Off (low), 1=On (high)
|         bit 1.1 [0x02] = sim cmd DIn 2, 0=Off (low), 1=On (high)
|         bit 1.2 [0x04] = sim cmd DIn 3, 0=Off (low), 1=On (high)
|         bit 1.3 [0x08] = sim cmd DIn 4, 0=Off (low), 1=On (high)
|         bit 1.4 [0x10] =
|         bit 1.5 [0x20] =
|         bit 1.6 [0x40] = RESET_CMD, 0=Normal Run, 1=Reset SIB (0->1 transition)
|         bit 1.7 [0x80] = COMM_ENB, 0=Disable ELCC Comm, 1=Enable
|
|    Byte 2:  Ch1 ES/Lock Cmd
|         bit 2.0 [0x01] = LOOP_LOCK, sim cmd Lock continuity loop, 0=Loop Open (not connected), 1=Loop Closed (device connected)
|         bit 2.1 [0x02] = DEV_LOCK, sim cmd System Lock at device, 0=UnLock, 1=Lock
|         bit 2.2 [0x04] = LOC_LOCK, sim cmd state of Local Lock from device, 0=UnLock, 1=Lock
|         bit 2.3 [0x08] =
|         bit 2.4 [0x10] = LOOP_ES, sim cmd ES continuity loop, 0=Loop Open (not connected), 1=Loop closed (device connected)
|         bit 2.5 [0x20] = DEV_ES, sim cmd ES at device, 0=Run (relay on), 1=Stop (relay off)
|         bit 2.6 [0x40] = LOC_ES, sim cmd Local ES input from device, 0=Run (+24V present), 1=Stop
|         bit 2.7 [0x80] =
|
|    Byte 3: Ch1 Digital In Cmd
|         bit 3.0 [0x01] = sim cmd DIn 1, 0=Off (low), 1=On (high)
|         bit 3.1 [0x02] = sim cmd DIn 2, 0=Off (low), 1=On (high)
|         bit 3.2 [0x04] = sim cmd DIn 3, 0=Off (low), 1=On (high)
|         bit 3.3 [0x08] = sim cmd DIn 4, 0=Off (low), 1=On (high)
|         bit 3.4 [0x10] =
|         bit 3.5 [0x20] =
|         bit 3.6 [0x40] = RESET_CMD, 0=Normal Run, 1=Reset SIB (0->1 transition)
|         bit 3.7 [0x80] = COMM_ENB, 0=Disable ELCC Comm, 1=Enable
|
|    Byte 4:  Ch2 ES/Lock Cmd
|         bit 4.0 [0x01] = LOOP_LOCK, sim cmd Lock continuity loop, 0=Loop Open (not connected), 1=Loop Closed (device connected)
|         bit 4.1 [0x02] = DEV_LOCK, sim cmd System Lock at device, 0=UnLock, 1=Lock
|         bit 4.2 [0x04] = LOC_LOCK, sim cmd state of Local Lock from device, 0=UnLock, 1=Lock
|         bit 4.3 [0x08] =
|         bit 4.4 [0x10] = LOOP_ES, sim cmd ES continuity loop, 0=Loop Open (not connected), 1=Loop closed (device connected)
|         bit 4.5 [0x20] = DEV_ES, sim cmd ES at device, 0=Run (relay on), 1=Stop (relay off)
|         bit 4.6 [0x40] = LOC_ES, sim cmd Local ES input from device, 0=Run (+24V present), 1=Stop
|         bit 4.7 [0x80] =
|
|    Byte 5: Ch2 Digital In Cmd
|         bit 5.0 [0x01] = sim cmd DIn 1, 0=Off (low), 1=On (high)
|         bit 5.1 [0x02] = sim cmd DIn 2, 0=Off (low), 1=On (high)
|         bit 5.2 [0x04] = sim cmd DIn 3, 0=Off (low), 1=On (high)
|         bit 5.3 [0x08] = sim cmd DIn 4, 0=Off (low), 1=On (high)
|         bit 5.4 [0x10] =
|         bit 5.5 [0x20] =
|         bit 5.6 [0x40] = RESET_CMD, 0=Normal Run, 1=Reset SIB (0->1 transition)
|         bit 5.7 [0x80] = COMM_ENB, 0=Disable ELCC Comm, 1=Enable
|
|    Byte 6:  Ch3 ES/Lock Cmd
|         bit 6.0 [0x01] = LOOP_LOCK, sim cmd Lock continuity loop, 0=Loop Open (not connected), 1=Loop Closed (device connected)
|         bit 6.1 [0x02] = DEV_LOCK, sim cmd System Lock at device, 0=UnLock, 1=Lock
|         bit 6.2 [0x04] = LOC_LOCK, sim cmd state of Local Lock from device, 0=UnLock, 1=Lock
|         bit 6.3 [0x08] =
|         bit 6.4 [0x10] = LOOP_ES, sim cmd ES continuity loop, 0=Loop Open (not connected), 1=Loop closed (device connected)
|         bit 6.5 [0x20] = DEV_ES, sim cmd ES at device, 0=Run (relay on), 1=Stop (relay off)
|         bit 6.6 [0x40] = LOC_ES, sim cmd Local ES input from device, 0=Run (+24V present), 1=Stop
|         bit 6.7 [0x80] =
|
|    Byte 7: Ch3 Digital In Cmd
|         bit 7.0 [0x01] = sim cmd DIn 1, 0=Off (low), 1=On (high)
|         bit 7.1 [0x02] = sim cmd DIn 2, 0=Off (low), 1=On (high)
|         bit 7.2 [0x04] = sim cmd DIn 3, 0=Off (low), 1=On (high)
|         bit 7.3 [0x08] = sim cmd DIn 4, 0=Off (low), 1=On (high)
|         bit 7.4 [0x10] =
|         bit 7.5 [0x20] =
|         bit 7.6 [0x40] = RESET_CMD, 0=Normal Run, 1=Reset SIB (0->1 transition)
|         bit 7.7 [0x80] = COMM_ENB, 0=Disable ELCC Comm, 1=Enable
|
|-----------------------------------------------------------
*/
void can_decode_ns2(void)
{
    BYTE sel, esl_cmd, di_cmd;
    bit flag;

    // extract cmd bytes for THIS node
    sel = ((BYTE)config[CFG_SIB_NODE] & 0x03) << 1;
    esl_cmd = can_rx2_data[sel+0];
    di_cmd = can_rx2_data[sel+1];

    // Set Simulated status (ignore non-simulated values)
    // Note: LOC_ES is not used here, but rather is handled by the SIM module
    if((esl_cmd ^ dib_esl_stat) & 0x37){
        esl_sim_set(esl_cmd);
    }

    if((di_cmd ^ dib_dio_stat) & 0x0F){
        din_sim_set(di_cmd & 0x0F);
    }

    // Enable/Disable Comm
    if(di_cmd & 0x80)
        flag = 1;
    else
        flag = 0;
    if(flag != comm_enb){
        comm_enb = flag;
    }


    if(di_cmd & 0x40)
        flag = 1;
    else
        flag = 0;
    if(flag != can_rst_flg){
        // only on 0->1 edge execute reset
        if(flag && !can_rst_flag)
            sw_rst_flg =  1;     // execute reset
        can_rst_flg = flag;
    }
}

/*
|-----------------------------------------------------------
|   CAN_CLEAR_NS2()  -  clear NS2 status data
|-----------------------------------------------------------
*/
void can_clear_ns2(void)
{
    esl_sim_set(0xFF);
    comm_enb = 1;
    can_rst_flg = 1;
}



/*
|-----------------------------------------------------------
|   CAN_CHECK_ERRORs() - check for and handle CAN errors
|
|   This rountine is called periodically from the main
|   loop to process CAN errors.
|-----------------------------------------------------------
*/
#if 0
void can_check_errors(void){
    static BYTE xdata old_overrun_cnt;
    static BYTE xdata old_ecnt;

    if(can_overrun_cnt != old_overrun_cnt){
        old_overrun_cnt = can_overrun_cnt;
//        printf("\nCAN Overrun Cnt:%bu ID:%02Xh", can_overrun_cnt, can_overrun_id);
    }

    if(can_ecnt != old_ecnt){
        old_ecnt = can_ecnt;
//        printf("\nCAN ECnt:%bu lerr:%02bXh", can_ecnt, can_lerr);
    }

}
#endif


/*
|-----------------------------------------------------------
|  CAN_DECODE_ACT()  - decode ACTION cmd messages
|
|  ACT summary:
|    Byte 0: Device Number SIB:20-2F SIM:10-13
|    Byte 1: Act Cmd
|    Byte 2: Val1 LSB
|    Byte 3: Val1 MSB
|    Byte 4: Val2 LSB
|    Byte 5: Val2 MSB
|    Byte 6: Val3 LSB
|    Byte 7: Val3 MSB
|
|
|  Command Types:
|    00      No Operation - echo back data values
|    01      Reset - Execute software reset
|    02      Get APP Version
|    03      Get BOOT Version
|    04      Set Config Parameter
|    05      Get Config Parameter
|    06      Get Config Parameter Default
|    07      Set All Config Defaults
|    10-14   Set DIB Config (part 0-4)
|    20-24   Get DIB Config (part 0-4)
|    30      Save DIB Config to NV
|
|  Data values vary according to the command type.
|
|  Command 01 - NOP
|  ---------------------------
|  Command Pkt:
|    Byte 0: Device Number SIB:20-2F SIM:10-13
|    byte 1:   0 = ACT_NOP
|    byte 2:   data 2
|    byte 3:   data 3
|    byte 4:   data 4
|    byte 5:   data 5
|    byte 6:   data 6
|    byte 7:   data 7
|
|  Response:
|    Byte 0: Device Number SIB:20-2F SIM:10-13
|    byte 1:   0 = ACT_NOP
|    byte 2:   data 2 (echo)
|    byte 3:   data 3 (echo)
|    byte 4:   data 4 (echo)
|    byte 5:   data 5 (echo)
|    byte 6:   data 6 (echo)
|    byte 7:   data 7 (echo)
|
|  Command 01 - Reset
|  ---------------------------
|  Command Pkt:
|    Byte 0: Device Number SIB:20-2F SIM:10-13 ALL:FF
|    byte 1:   1 = ACT_RST
|    byte 2:   AA    must be AA
|    byte 3:   55    must be 55
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    Byte 0: Device Number SIB:20-2F SIM:10-13
|    byte 1:   1 = ACT_RST
|    byte 2:   AA
|    byte 3:   55
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|  Response packet is sent prior to reset execution.
|  For ALL devices, no response is sent
|
|  Command 02 - Get APP Version
|  Command 03 - Get BOOT Version
|  ---------------------------------
|  Command Pkt:
|    Byte 0: Device Number SIB:20-2F SIM:10-13
|    byte 1:   2 = ACT_GET_AVER / 3 = ACT_GET_BVER
|    byte 2:   00
|    byte 3:   00
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    Byte 0: Device Number SIB:20-2F SIM:10-13
|    byte 1:   2 = ACT_GET_AVER / 3 = ACT_GET_BVER
|    byte 2:   Minor Revision Code: 8-bit integer value: YY=0-99
|    byte 3:   Major Revsion
|              bits 3.3-3.0: Major revision code: X=0-9
|              bits 3.7-3.4: reserved
|    byte 4:   LSB of YMD code
|    byte 5:   MSB of YMD code
|              bits 5.7-5.1 = Year, 7-bit integer, with base year 2002:
|                             0=2002, 1=2003, 127=2127
|              bits 5.0-4.5 = Month, 4-bit integer:
|                             1=Jan.. 12=Dec
|              bits 4.4-4.0 = Day of Month, 5-bit integer
|                             1=day #1,  31=day #31
|    byte 6:   LSB of unit serial number
|    byte 7:   MSB of unit serial number
|
|  Command 04 - Set Configuration Parameter
|  ----------------------------------------
|  Command Pkt:
|    Byte 0: Device Number SIB:20-2F SIM:10-13
|    byte 1:   4 = ACT_SET_CFG
|    byte 2:   parameter number (0..127)
|    byte 3:   00
|    byte 4:   New Parameter Value, LSB
|    byte 5:   New Parameter Value, MSB
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    Byte 0: Device Number SIB:20-2F SIM:10-13
|    byte 1:   4 = ACT_SET_CFG
|    byte 2:   Parameter number (0..127)
|    byte 3:   00
|    byte 4:   New Parameter Value, LSB
|    byte 5:   New Parameter Value, MSB
|    byte 6:   00
|    byte 7:   00
|
|
|  Command 05 - Get Configuration Parameter
|  Command 06 - Get Default Parameter
|  ----------------------------------------
|  Command Pkt:
|    Byte 0: Device Number SIB:20-2F SIM:10-13
|    byte 1:   5 = ACT_GET_CFG / 6 = ACT_GET_CFG_DEF
|    byte 2:   parameter number (0..127)
|    byte 3:   00
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    Byte 0: Device Number SIB:20-2F SIM:10-13
|    byte 1:   5 = ACT_GET_CFG / 6 = ACT_GET_CFG_DEF
|    byte 2:   Parameter number (0..127)
|    byte 3:   00
|    byte 4:   Current Parameter Value, LSB
|    byte 5:   Current Parameter Value, MSB
|    byte 6:   00
|    byte 7:   00
|
|  Command 07 - Set NV Defaults
|  ----------------------------------------
|  Command Pkt:
|    Byte 0: Device Number SIB:20-2F SIM:10-13
|    byte 1:   7 = ACT_SET_CFG_DEF
|    byte 2:   AA    must be AA
|    byte 3:   55    must be 55
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|  Response:
|    byte 0:   06 - Report NV Defaults loaded
|    byte 1:   7 = ACT_SET_CFG_DEF
|    byte 2:   AA
|    byte 3:   55
|    byte 4:   00
|    byte 5:   00
|    byte 6:   00
|    byte 7:   00
|
|
|  Command 10-14 - Set DIB Config (part 0-4)
|  ----------------------------------------
|  Command Pkt:
|    Byte 0: Device Number SIB:20-2F SIM:10-13
|    byte 1:   10h-14h - ACT_SET_PCFG_0-4
|              0                1         2         3          4
|    byte 2:   0                RsvCap1   Name[2]   Name[8]    Name[14]
|    byte 3:   0                RsvCap2   Name[3]   Name[9]    Name[15]
|    byte 4:   Device ID, LSB   RsvCap3   Name[4]   Name[10]   Name[16]
|    byte 5:   Device ID, MSB   RsvCap4   Name[5]   Name[11]   Name[17]
|    byte 6:   EStop Cap        Name[0]   Name[6]   Name[12]   Name[18]
|    byte 7:   Lock Cap         Name[1]   Name[7]   Name[13]   Name[19]
|
|  Response:
|    Byte 0: Device Number SIB:20-2F SIM:10-13
|    byte 1:   10h-14h - ACT_SET_PCFG_0-4
|              0                1         2         3          4
|    byte 2:   Serno, LSB       RsvCap1   Name[2]   Name[8]    Name[14]
|    byte 3:   Serno, MSB       RsvCap2   Name[3]   Name[9]    Name[15]
|    byte 4:   Device ID, LSB   RsvCap3   Name[4]   Name[10]   Name[16]
|    byte 5:   Device ID, MSB   RsvCap4   Name[5]   Name[11]   Name[17]
|    byte 6:   EStop Cap        Name[0]   Name[6]   Name[12]   Name[18]
|    byte 7:   Lock Cap         Name[1]   Name[7]   Name[13]   Name[19]
|
|  Command 20-24 - Get DIB Config (parts 0-4)
|  ----------------------------------------
|  Command Pkt:
|    Byte 0: Device Number SIB:20-2F SIM:10-13
|    byte 1:   20h-24h - ACT_GET_PCFG_0-4
|    byte 2:   0
|    byte 3:   0
|    byte 4:   0
|    byte 5:   0
|    byte 6:   0
|    byte 7:   0
|
|  Response:
|    Byte 0: Device Number SIB:20-2F SIM:10-13
|    byte 1:   10h-14h - ACT_SET_PCFG_0-4
|              0                1         2         3          4
|    byte 3:   Serno, MSB       RsvCap2   Name[3]   Name[9]    Name[15]
|    byte 4:   Device ID, LSB   RsvCap3   Name[4]   Name[10]   Name[16]
|    byte 5:   Device ID, MSB   RsvCap4   Name[5]   Name[11]   Name[17]
|    byte 6:   EStop Cap        Name[0]   Name[6]   Name[12]   Name[18]
|    byte 7:   Lock Cap         Name[1]   Name[7]   Name[13]   Name[19]
|
|  Command 30 - Save DIB Config in NV
|  ----------------------------------------
|  Command Pkt:
|    Byte 0: Device Number SIB:20-2F SIM:10-13
|    byte 1:   30h = ACT_SAV_PCFG
|    byte 2:   0
|    byte 3:   0
|    byte 4:   0
|    byte 5:   0
|    byte 6:   0
|    byte 7:   0
|
|  Response:
|    Byte 0: Device Number SIB:20-2F SIM:10-13
|    byte 1:   30h = ACT_SAV_PCFG
|    byte 2:   0
|    byte 3:   0
|    byte 4:   0
|    byte 5:   0
|    byte 6:   0
|    byte 7:   0
|
|
|-----------------------------------------------------------
*/
void can_decode_act(void)
{
    BYTE cmd;
    int data1, data2, data3;

    // check if this is our Action Cmd - else ignore
    if((can_rx3_data[0] != can_act_id)
       && (can_rx3_data[0] != 0xFF))    // All Devices
        return;


    cmd = can_rx3_data[1];
    data1 = can_rx3_data[2] + (can_rx3_data[3] << 8);
    data2 = can_rx3_data[4] + (can_rx3_data[5] << 8);
    data3 = can_rx3_data[6] + (can_rx3_data[7] << 8);


    if(can_rx3_data[0] == 0xFF){  // ALL DEVICES
        if(cmd != ACT_RST)
            return;   // only RST cmd allowed
    }

#if 0
    if((BYTE)config[CFG_DB_PRT] & DBPRT_ACT_04) {
        printf("\nAct ID:%02bXh cmd:%02bXh  Val1:% 5d[%04X]",
            can_act_id, cmd, data1, data1);
        printf(" Val2:% 5d[%04X] Val3:% 5d[%04X]",
            data2, data2, data3, data3);
    }
#endif

    switch(cmd){
        case ACT_NOP:  /* 0x01 NOP with echo */
            break;

        case ACT_RST:   /* 0x01 Reset */
            if(data1 == 0x55AA){ /* security code? */
                sw_rst_flg = 1;  /* do reset from main loop - after TX complete */
            }
            break;

        case ACT_GET_AVER:   /* 0x02 get APP Version */
            data1 = App_Version_Minor   /* 0-99 */
                   | ((App_Version_Major & 0x07)<<8); /* 0..9 */
            data2 = (App_Version_Day & 0x1F) /* 1..31*/
                   | ((App_Version_Month & 0x0F)<<5)  /* 1..12 */
                   | ((App_Version_Year & 0x7F)<<9);  /* 00..99 */
            data3 = config[CFG_SERNO];
            break;

        case ACT_GET_BVER:   /* 0x03 get BOOT Version */
            data1 = BTOW(*BootVersMajor, *BootVersMinor);
            data2 = 0;   // date unknown
            data3 = 0;   // date unknown
            break;

        case ACT_SET_CFG:   /* 0x04 Set Config Parameter */
            if(can_rx3_data[2] < CONFIG_SIZE){
                config[can_rx3_data[2]] = data2;
                cfg_save();
                /* consider adding action logic here? */
            }
            /* fall thru to next cmd for response */

        case ACT_GET_CFG:   /* 0x05 Get Config Parameter */
            if(can_rx3_data[2] < CONFIG_SIZE)
                data2 = config[can_rx3_data[2]];
            else
                data2 = 0;
            data3 = 0;
            break;

        case ACT_GET_CFG_DEF:   /* 0x06 Get Config Parameter DEFAULT */
            if(can_rx3_data[2] < CONFIG_SIZE)
                data2 = cfg_def[can_rx3_data[2]];
            else
                data2 = 0;
            data3 = 0;
            break;

        case ACT_SET_CFG_DEF:    //  0x07 Set NVCFG Defaults
            if(data1 == 0x55AA){  /* security code? */
                cfg_load_def();
            }
            else {
                data1 = 0xFF;   // return FAILED
            }
            break;

        case ACT_SET_PCFG_0:  /* 0x10-14: Set DIB Config */
        //    Byte 0: Device Number SIB:20-2F SIM:10-13
        //    byte 1:   10h-14h - ACT_SET_PCFG_0-4
        //              0                1         2         3          4
        //    byte 2:   0                RsvCap1   Name[2]   Name[8]    Name[14]
        //    byte 3:   0                RsvCap2   Name[3]   Name[9]    Name[15]
        //    byte 4:   Device ID, LSB   RsvCap3   Name[4]   Name[10]   Name[16]
        //    byte 5:   Device ID, MSB   RsvCap4   Name[5]   Name[11]   Name[17]
        //    byte 6:   EStop Cap        Name[0]   Name[6]   Name[12]   Name[18]
        //    byte 7:   Lock Cap         Name[1]   Name[7]   Name[13]   Name[19]

            // cannot set SERNO
            config[CFG_DEV_ID] = data2;
            config[CFG_CAPABILITIES] = data3;
            // fall through to next cmd for response

        case ACT_GET_PCFG_0:  /* 0x20-21: Get DIB Config */
        //    Byte 0: Device Number SIB:20-2F SIM:10-13
        //    byte 1:   20h-24h - ACT_GET_PCFG_0-4
        //              0                1         2         3          4
        //    byte 2:   Serno, LSB       RsvCap1   Name[2]   Name[8]    Name[14]
        //    byte 3:   Serno, MSB       RsvCap2   Name[3]   Name[9]    Name[15]
        //    byte 4:   Device ID, LSB   RsvCap3   Name[4]   Name[10]   Name[16]
        //    byte 5:   Device ID, MSB   RsvCap4   Name[5]   Name[11]   Name[17]
        //    byte 6:   EStop Cap        Name[0]   Name[6]   Name[12]   Name[18]
        //    byte 7:   Lock Cap         Name[1]   Name[7]   Name[13]   Name[19]
            data1 = config[CFG_SERNO];
            data2 = config[CFG_DEV_ID];
            data3 = config[CFG_CAPABILITIES];
            break;

        case ACT_SET_PCFG_1:  /* 0x10-14: Set DIB Config */
            config[CFG_ID_RESV1] = data1;
            config[CFG_ID_RESV2] = data2;
            config[CFG_DEV_NAM] = data3;
            // fall through to next cmd for response
        case ACT_GET_PCFG_1:  /* 0x20-21: Get DIB Config */
            data1 = config[CFG_ID_RESV1];
            data2 = config[CFG_ID_RESV2];
            data3 = config[CFG_DEV_NAM];
            break;

        case ACT_SET_PCFG_2:  /* 0x10-14: Set DIB Config */
            config[CFG_DEV_NAM_2] = data1;
            config[CFG_DEV_NAM_4] = data2;
            config[CFG_DEV_NAM_6] = data3;
            // fall through to next cmd for response
        case ACT_GET_PCFG_2:  /* 0x20-21: Get DIB Config */
            data1 = config[CFG_DEV_NAM_2];
            data2 = config[CFG_DEV_NAM_4];
            data3 = config[CFG_DEV_NAM_6];
            break;

        case ACT_SET_PCFG_3:  /* 0x10-14: Set DIB Config */
            config[CFG_DEV_NAM_8] = data1;
            config[CFG_DEV_NAM_10] = data2;
            config[CFG_DEV_NAM_12] = data3;
            // fall through to next cmd for response
        case ACT_GET_PCFG_3:  /* 0x20-21: Get DIB Config */
            data1 = config[CFG_DEV_NAM_8];
            data2 = config[CFG_DEV_NAM_10];
            data3 = config[CFG_DEV_NAM_12];
            break;

        case ACT_SET_PCFG_4:  /* 0x10-14: Set DIB Config */
            config[CFG_DEV_NAM_14] = data1;
            config[CFG_DEV_NAM_16] = data2;
            config[CFG_DEV_NAM_18] = data3;
            // fall through to next cmd for response
        case ACT_GET_PCFG_4:  /* 0x20-21: Get DIB Config */
            data1 = config[CFG_DEV_NAM_14];
            data2 = config[CFG_DEV_NAM_16];
            data3 = config[CFG_DEV_NAM_18];
            break;

        case ACT_SAV_PCFG:  /* 0x28 - Save DIB Config in NV */
           cfg_save();
           // Note: Interrupts are disabled during save, so RS485
           //       comm and CAN comm is blocked.   Typically this
           //       results in a UART RX FIFO overrun.
           break;


        default:  /* all other cmds just echo */
            break;
    }

#if 0
    if((BYTE)config[CFG_DB_PRT] & DBPRT_ACT_04) {
        printf("\nAct ID:%02bXh Rsp:%02bXh  Val1:% 5d[%04X]",
            can_act_id, cmd, data1, data1);
        printf(" Val2:% 5d[%04X] Val3:% 5d[%04X]",
            data2, data2, data3, data3);
    }
#endif


    if(can_rx3_data[0] == 0xFF){  // ALL DEVICES
        return;    // no response for ALL DEVICE cmds
    }

    /* format data to send - often echo of what we received */
    can_tx_data[0] = can_act_id;
    can_tx_data[1] = cmd;
    can_tx_data[2] = LOWBYTE(data1);
    can_tx_data[3] = HIGHBYTE(data1);
    can_tx_data[4] = LOWBYTE(data2);
    can_tx_data[5] = HIGHBYTE(data2);
    can_tx_data[6] = LOWBYTE(data3);
    can_tx_data[7] = HIGHBYTE(data3);

    /* send response */
    can_send(ACT_RSP_ID);   /* 0x608 */



}

#endif  // SIB


#if (BOARD == ESM)

/*
|--------------------------------------------------------------------------
|  CAN_DECODE_TM1()
|
|  Format:
|
|  Byte 0:   X position LSB  (Head/Foot), 0.1 mm
|  Byte 1:   X position MSB
|            bits: 1.6..0.0 = 15-bit 2's comp X position (x0.1mm)
|                             range: -1638.4mm to +1638.3mm
|            bit 1.7:  XIM - X axis In Motion
|                      0 = X not moving, 1=X motor moving
|
|  Byte 2:   Y position LSB  (left/right), 0.1 mm
|  Byte 3:   Y position MSB
|            bits: 3.6..2.0 = 12-bit 2's comp Y position (x0.1mm)
|                             range: -204.8mm to +204.7mm
|            bit 3.4:  spare (reserved
|            bit 3.5:  SES - System E-Stop
|                      0 = normal, 1=System Estop Asserted (no remote motions)
|            bit 3.6:  DRM - Display Relative Mode
|                      0 = absolute mode, 1=relative mode
|            bit 3.7:  YIM - Y axis In Motion
|                      0 = Y not moving, 1=Y motor moving
|
|  Byte 4:   Z position LSB  (Up/Down), 0.1 mm
|  Byte 5:   Z position MSB
|            bits: 5.6..4.0 = 15-bit 2's comp Z position (x0.1mm)
|                             range: -1638.4mm to +1638.3mm
|            bit 5.7:  ZIM - Z axis In Motion
|                      0 = Z not moving, 1=Z motor moving
|
|  Byte 6:   Travel Limits
|            bit 6.0:  XLL, X Low Limit
|                      0=not at low limit, 1=Low Limit Reached
|            bit 6.1:  XHL, X High Limit
|                      0=not at high limit, 1=High Limit Reached
|            bit 6.2:  YLL, Y Low Limit
|                      0=not at low limit, 1=Low Limit Reached
|            bit 6.3:  YHL, Y High Limit
|                      0=not at high limit, 1=High Limit Reached
|            bit 6.4:  ZLL, Z Low Limit
|                      0=not at low limit, 1=Low Limit Reached
|            bit 6.5:  ZHL, Z High Limit
|                      0=not at high limit, 1=High Limit Reached
|            bit 6.6:  ES, Emergency Stop
|                      0=normal, 1=Estop relay is open (no motions)
|            bit 6.7:  TLB, Travel Limit Bypass
|                      0=normal, 1=Travel Limits are Bypassed
|
|  Byte 7:   Error Code
|            bits 7.7..7.0 = 8-bit unsigned error code value:
|                      0 = no error
|                     else error # (TBD)
|
|--------------------------------------------------------------------------
*/
void can_decode_tm1(void)
{
    /* currently we only use ESTOP bit....*/
    if(can_rx2_data[3] & 0x20)
        sys_estop = 1;
    else
        sys_estop = 0;

    if(can_rx2_data[6] & 0x40)
        tbl_estop = 1;
    else
        tbl_estop = 0;

}

/*
|--------------------------------------------------------------------------
|  CAN_DECODE_TM2()
|
|  Format:
|
|  Byte 0:   P position (Pitch)
|            bits: 0.7..0.0 = 8-bit 2's comp Tilt position (x0.1deg)
|                             range: -12.8deg to +12.7deg
|
|  Byte 1:   R position (Roll)
|            bits: 1.7..1.0 = 8-bit 2's comp Roll position (x0.1deg)
|                             range: -12.8deg to +12.7deg
|
|  Byte 2:   PR Limits
|            bit 2.0 [0x01] = PIM, P axis In Motion
|                      0 = P not moving, 1=P motor moving
|            bit 2.1 [0x02] = PLL, P Low Limit
|                      0=not at low limit, 1=Low Limit Reached
|            bit 2.2 [0x04] = PHL, P High Limit
|                      0=not at high limit, 1=High Limit Reached
|            bit 2.3 [0x08] = RIM, R axis In Motion
|                      0 = R not moving, 1=R motor moving
|            bit 2.4 [0x10] = RLL, R Low Limit
|                      0=not at low limit, 1=Low Limit Reached
|            bit 2.5 [0x20] = RHL, R High Limit
|                      0=not at high limit, 1=High Limit Reached
|            bit 2.6 [0x40] = CRX, CAN RX
|                      0=no HC1/AC1 detected, 1=HC1 or AC1 detected
|            bit 2.7 [0x80] = DRM - Display Relative Mode
|                      0 = absolute mode, 1=relative mode
|
|  Byte 3:   Misc.
|            bit 3.0 = Beep
|                      0 = normal, 1=Generate Beep (0->1)
|            bit 3.1 = CZ, Collizion Zone
|                      0 = normal, 1=motions restricted by collision zone
|            bit 3.2 = Reserved
|            bit 3.3 = Reserved
|            bits 3.7-3.4 = RSW, Rotary Switch
|                      0000 = position 0
|                       ..       ..
|                      1001 = position 9
|
|  Byte 4:   Status
|            bit 4.0 [0x01] = BSA, CAN Bus A connection present
|                      0=no CAN A connection, 1=CAN A is connected
|            bit 4.1 [0x02] = BSB, CAN Bus B connection present
|                      0=no CAN B connection, 1=CAN B is connected
|            bit 4.2 [0x04] = WIM, W-axis (Yaw) in Motion
|                      0=W not moving, 1=W moving
|            bit 4.3 [0x08] = TS1, Table Estop #1
|                      0=released (run), 1=activated (stop)
|            bit 4.4 [0x10] = TS1, Table Estop #1
|                      0=released (run), 1=activated (stop)
|            bit 4.5 [0x20] = HME, Handcontrol Motion Enable
|                      0=not enabled, 1=enabled for motion
|            bit 4.6 [0x40] = RME, Remote Motion Enable
|                      0=not enabled, 1=enabled for motion
|            bit 4.7 [0x80] = REA, Remote Enable Active
|                      0=not enabled by REMOTE
|                      1=Motion circuits enabled for motions by REMOTE
|                      (reports final motion enable status)
|
|  Byte 5:   W position (Yaw) - [not used]
|            bits: 0.7..0.0 = 8-bit 2's comp Tilt position (x0.1deg)
|                             range: -12.8deg to +12.7deg
|  Byte 6:   CAN Protocol Version
|            bit 6.0 = Vers.0
|            bit 6.1 = Vers.1
|            bit 6.2 = Vers.2
|            bit 6.3 = Vers.3
|            bits 6.3-6.0 form a 4-bit value which identifies which
|            can protocol version is in force.   These bits can be
|            used to provide backwords compatiblity for older units.
|               0 = original V1.1 - Proto systems
|               1 = new V2.2 systems
|               2..15 = reserved.
|
|            bit 6.4 = Reserved
|            bit 6.5 = Reserved
|            bit 6.6 = Reserved
|            bit 6.7 = Reserved
|
|  Byte 7:   Reserved
|
|
|--------------------------------------------------------------------------
*/
void can_decode_tm2(void)
{

    if(can_rx3_data[4] & 0x08)
        tbl_es_1 = 1;
    else
        tbl_es_1 = 0;

    if(can_rx3_data[4] & 0x10)
        tbl_es_2 = 1;
    else
        tbl_es_2 = 0;

    /* Remote Motion Enable */
    if(can_rx3_data[4] & 0x40)
        rme = 1;
    else
        rme = 0;

}



/*
|--------------------------------------------------------------------------
|  CAN_SEND_TM7()  -  build and send TM7 CAN data packet
|
|  This routine formats data into the required TM7 CAN packet format,
|  and then sends it.
|
|
|   Format:
|    Byte 0: Moten Status
|               bit 0:  [0x01] Moten Relay Status
|                        0=off, 1=on
|               bit 1:  [0x02] TM Comm Stat
|                        0=Comm not OK (no MOTEN)
|                        1=TM Comm OK
|               bit 2:  [0x04] E-STOP
|                        0=normal
|                        1=ESTOP active (no MOTEN)
|               bit 3:  [0x08] RME
|                        0=Remote Motion Enable disabled
|                        1=Remote Motion Enable Requested
|               bit 4:  [0x10] AC_MEN
|                        0=AC1 doesn't request MOTEN
|                        1=AC1 requests MOTEN
|               bit 5:  0 - reserved
|               bit 6:  0 - reserved
|               bit 7:  0 - reserved
|
|    byte 1: ELCC Status
|               bit 0: [0x01] ELCC MODE
|                        0 = STC Mode (no ELCC), 1=ELCC Mode
|               bit 1: [0x02] SYS_ESTOP
|                        0 = System Estop Clear, 1=Set (stop)
|               bit 2: [0x04] SYS LOCK
|                        1 = System Interlock Set (stop)
|               bit 3: [0x08] reserved
|               bit 4: [0x10] reserved
|               bit 5: [0x20] reserved
|               bit 6: [0x40] reserved
|               bit 7: [0x80] reserved
|
|    byte 2: Reserved - 00
|    byte 3: Reserved - 00
|
|    ** Bytes 4-7 show S/W version info **
|    byte 4: Minor Revision Code: 8-bit integer value: YY=0-99
|    byte 5: Major Revsion
|              bits 3.3-3.0: Major revision code: X=0-9
|              bits 3.7-3.4: reserved
|    byte 6: LSB of YMD code
|    byte 7: MSB of YMD code
|              bits 7.7-7.1 = Year, 7-bit integer, with base year 2002:
|                             0=2002, 1=2003, 127=2127
|              bits 7.0-6.5 = Month, 4-bit integer:
|                             1=Jan.. 12=Dec
|              bits 6.4-6.0 = Day of Month, 5-bit integer
|                             1=day #1,  31=day #31
|
|--------------------------------------------------------------------------
*/
void can_send_tm7(void)
{
    WORD ymd;

    /* start with all OFF */
    can_tx_data[0] = 0;
    if(moten)
        can_tx_data[0] |= 0x01;
    if(can_rx2_ok && can_rx3_ok)
        can_tx_data[0] |= 0x02;
    if(tbl_estop || sys_estop)
        can_tx_data[0] |= 0x04;
    if(rme)
        can_tx_data[0] |= 0x08;
    if(ac1_men)
        can_tx_data[0] |= 0x10;

    can_tx_data[1] = 0;
    if(elcc_mode)
        can_tx_data[1] |= 0x01;
    if(dib_esl_stat & SYS_ES)
        can_tx_data[1] |= 0x02;
    if(dib_state != UNLOCK_ST)
        can_tx_data[1] |= 0x04;

    can_tx_data[2] = 0;
    can_tx_data[3] = 0;

    ymd = (App_Version_Day & 0x1F) /* 1..31*/
         | ((App_Version_Month & 0x0F)<<5)  /* 1..12 */
         | ((App_Version_Year & 0x7F)<<9);  /* 00..99 */

    can_tx_data[4] = App_Version_Minor;  /* 0-99 */
    can_tx_data[5] = App_Version_Major & 0x07;
    can_tx_data[6] = LOWBYTE(ymd);
    can_tx_data[7] = HIGHBYTE(ymd);

    can_send(0x207);  /* TM7 */

}
#endif   // ESM


#endif  // USE_CAN

/* end can.c */

