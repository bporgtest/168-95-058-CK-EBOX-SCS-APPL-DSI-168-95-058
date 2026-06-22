/*  
|=========================================================================
|
|  DIB_COMM.C  - DIB COMM routines
|
|  Routines to handle Serial communications with the Controller
|  using UART0 of SiLabs 8051C501.
|
|  These publice routines are included:
|   COMM_INIT()  -  initialize HandPiece Comm link
|   COMM_UPDATE()  -   look for and process commands from Master Controller
|   COMM_SEND_RSP()  -  Send a response message to Master
|
|  These local routines are included:
|   COMM_TX() - send char to Hand Piece
|   COMM_UART0_ISR()  -   UART interrupt service routine
|
|
|
|  Created:  10/04/06  S. Taylor
|=========================================================================
*/

#include <string.h>      // strcpy
#include "compiler_defs.h"    // Compiler macros
#include "C8051F500_defs.h"   // Register Defines

#include "dib.h"
#define COMM_C
#include "comm.h"     // global defines
#undef  COMM_C
#include "cfg.h"      // Config routines


/*
|-------------------------------------------------------------------------
|   COMM_INIT()  -  initialize HandPiece Comm link
|
|   Init UART0
|   Init TIMER1 for baudclock
|
|--------------------------------------------------------------------------
*/
void comm_init(void)
{
    WORD baud_reload;

    /* Setup UART0
     |  Format:  8N1
     |  Use dedicated Baud Rate Generator:
     |  for: 115200 baud
     |     Reload = 65536-(sysclk/2*baud)=65536-(24.0E6/2/115200)=65536-104.16=65432
     |  for: 250000 baud
     |     Reload = 65536-(sysclk/2*baud)=65536-(24.0E6/2/250000)=65536-48.0=65488
     |  for: 500000 baud
     |     Reload = 65536-(sysclk/2*baud)=65536-(24.0E6/2/500000)=65536-24.0=65512
     |
     */
    baud_reload = -((WORD)config[CFG_BAUD_DIV]);

    SFRPAGE = CONFIG_PAGE;        //Port SFR's on Configuration page (0F)
    SBRLH0 = HIGHBYTE(baud_reload);  // (0F)
    SBRLL0 = LOWBYTE(baud_reload);
    SBCON0 = 0x43;   // (0F) Enable, prescale = 1


    /*
     |  Use Timer 1 for delay timing with same rate as baud
     |  (provides time delay between RX and TX)
     |
     |  Timer1 CLK = SYSCLK = 24.0E6
     |  for: 115200 baud
     |     Reload = 256-(sysclk/2*baud)=256-(24.0E6/2/115200)=256-104.16=152
     |  for: 250000 baud
     |     Reload = 256-(sysclk/2*baud)=256-(24.0E6/2/250000)=256-48.0=208
     |  for: 500000 baud
     |     Reload = 256-(sysclk/2*baud)=256-(24.0E6/2/500000)=256-24.0=232
    */
    CKCON |= 0x08;   // (all) Timer1.clk=sysclk, timer0.clk=unchanged
//    TH1 = 232;       // 500000 baud
    TH1 = 208;       // (all) 250000 baud

    TMOD = (TMOD & 0x0F) | 0x20;  // (all) Timer1=8-bit autoreload (mode2)
    TL1 = 0xFF;      // (all) immediate reload
    TR1 = 1;         // (all) go


    SFRPAGE = ACTIVE_PAGE;  /* Default SFR page (0) */
    SCON0 = 0x10;    // (all) mode 0: 8-bit UART, RX enabled, TB81=0 (ISR vector to APP, see bootloader)
    SMOD0 = 0x0C;    // (0) No parity, 8-bits, 1-stop

    TI0 = 0;         // SCON.0 (all) ready to send
    RI0 = 0;         // SCON.1 (all) none received
    comm_rx_cnt = 0;   // RX byte counter
    comm_rx_size = 0;  // expected size of RX msg
    comm_rx_rdy = 0;   // not ready
//    PS0 = 0;         // IP.4 (all) low priority interrupt
    PS0 = 1;         // IP.4 (all) High priority interrupt
    ES0 = 1;         // IE.4 (all) enable UART0 interrupts (RX & TX)

    // set Transceiver to RX mode
    DE = 0;
    RE_N = 0;        // RX mode

    comm_tx_cnt = 0;
    comm_tx_flg = 0;

#if (BOARD == SIB)
    comm_enb = 1;   // SIB only
#endif

}


/*
|-------------------------------------------------------------------------
|  DIB_UPDATE()  -   look for and process commands from Master Controller
|
|  This routine is called each pass through the main loop.  It will
|  check for newly received command messages from the Master Controller
|  and when found, it will:
|      a)  Decode message
|      b)  Verify integrity (ignore if bad)
|      c)  Execute command
|      d)  Return Response
|
|  Note: This routine runs from the main loop tread.
|--------------------------------------------------------------------------
*/
void comm_update(void)
{
    BYTE len;
    BYTE i;
    BYTE cmd_type;
    WORD addr;
    BYTE n;
    BYTE sel;



    if(comm_rx_rdy){   /* has a message been received? */
        comm_rx_rdy = 0;

#if (BOARD == SIB)
        if(!comm_enb)   // ignore all comm if disabled (SIB only)
             return;

        if(dib_state == INIT_ST)   // wait for NetSIM to wakeup
             return;
#endif

        STAT_LED_N = 0;   // STAT LED = on

        /* First Verify basic integrity */

        // Process message
        if(comm_rx_msg[RX_STRT_0] != DIB_SOH_01){
            if((BYTE)config[CFG_ERR_ENB] & ERR_COMM_ENB)
                dib_set_error(DIB_BADCMD_ERR);
            goto cmd_done;
        }

        len = comm_rx_msg[RX_DLEN_2]+5;   // total size of message

        // Verify CRC (checksum)
        comm_crc = 0;
#if COMM_USE_CRC
        for(i=0; i<len-2; i++)
            calc_crc(comm_rx_msg[i]);
#else
        for(i=0; i<len-2; i++)
           comm_crc += comm_rx_msg[i];
#endif


        if((comm_rx_msg[len-2] != LOWBYTE(comm_crc))
           || (comm_rx_msg[len-1] != HIGHBYTE(comm_crc))){
            if((BYTE)config[CFG_ERR_ENB] & ERR_COMM_ENB)
                dib_set_error(DIB_BADCRC_ERR);
            goto cmd_done;
        }

        cmd_type = comm_rx_msg[RX_TYPE_1];

        // Now decode commands
        switch(cmd_type){
            case DIB_PING_CMD:
               comm_send_rsp(DIB_PONG_RSP, 0);
               break;

            case DIB_GETDEVID_CMD:
               comm_tx_msg[TX_DATA_3+0] = LOWBYTE(config[CFG_DEV_ID]);
               comm_tx_msg[TX_DATA_3+1] = HIGHBYTE(config[CFG_DEV_ID]);
               comm_tx_msg[TX_DATA_3+2] = LOWBYTE(config[CFG_SERNO]);
               comm_tx_msg[TX_DATA_3+3] = HIGHBYTE(config[CFG_SERNO]);
               comm_tx_msg[TX_DATA_3+4] = App_Version_Minor;
               comm_tx_msg[TX_DATA_3+5] = App_Version_Major;
               comm_tx_msg[TX_DATA_3+6] = App_Version_Day;
               comm_tx_msg[TX_DATA_3+7] = App_Version_Month;
               comm_tx_msg[TX_DATA_3+8] = App_Version_Year;
               comm_tx_msg[TX_DATA_3+9] = 0;   // App Mode
               comm_tx_msg[TX_DATA_3+10] = *BootVersMinor;
               comm_tx_msg[TX_DATA_3+11] = *BootVersMajor;
               comm_tx_msg[TX_DATA_3+12] = (BOARD << 4) + PROTOCOL_VERSION;
               dib_comm_stat |= COMM_ID;      // 1=DIB ID has been sent
               comm_send_rsp(DIB_DEVID_RSP, 13);
               break;

            case DIB_RESET_CMD:
               // Cmd must include magic key - else don't reset
               if( (comm_rx_msg[RX_DATA_3+0] != 0x55)
                 || (comm_rx_msg[RX_DATA_3+1] != 0xAA)
                 || (comm_rx_msg[RX_DLEN_2] < 2)){
                   comm_tx_msg[TX_DATA_3+0] = 0x01;  // Bad Key error
                   comm_send_rsp(DIB_RESET_RSP, 1);
               }
               else {
                   comm_tx_msg[TX_DATA_3+0] = 0x00;  // OK
                   // Send ACK message - then reset
                   comm_send_rsp(DIB_RESET_RSP, 1);
                   do_sw_reset();  /* Reset Whole System */
               }
               break;

            case DIB_GETNAME_CMD:
               // Copy Software Name String (up to 20 chars)
               for(i=0; i<20; i++){
                   comm_tx_msg[TX_DATA_3+i] = SoftwareName[i];
                   if(SoftwareName[i] == 0)
                       break;
               }
               comm_send_rsp(DIB_GETNAME_RSP, i+1);
               break;

            case DIB_NVRD_CMD:
               if (comm_rx_msg[RX_DLEN_2] >= 3) {  // must include addr+sel+len
                   addr = comm_rx_msg[RX_DATA_3+0];    // NV Addr 0..127
                   if(addr > CONFIG_SIZE-1)
                       addr = CONFIG_SIZE-1;
                   if(comm_rx_msg[RX_DATA_3+1])    // 0=config[] 1=cfg_def[]
                       sel = 1;
                   else
                       sel = 0;
                   len = comm_rx_msg[RX_DATA_3+2];  // Number of WORDS to return
                   if(len > (DIB_TX_SIZ-7)/2)  // don't overrun buffer
                      len = (DIB_TX_SIZ-7)/2;

                   comm_tx_msg[TX_DATA_3+0] = addr;
                   comm_tx_msg[TX_DATA_3+1] = sel;
                   n = TX_DATA_3+2;
                   for(i=0; i<len; i++){
                       if(addr > CONFIG_SIZE-1)
                           break;
                       if(sel){
                           comm_tx_msg[n++] = LOWBYTE(cfg_def[addr]);
                           comm_tx_msg[n++] = HIGHBYTE(cfg_def[addr]);
                       }
                       else{
                           comm_tx_msg[n++] = LOWBYTE(config[addr]);
                           comm_tx_msg[n++] = HIGHBYTE(config[addr]);
                       }
                       addr++;
                   }
                   comm_send_rsp(DIB_NVRD_RSP, (i*2)+2);
               }
               else {  // else ignore on bad length
                   if((BYTE)config[CFG_ERR_ENB] & ERR_COMM_ENB)
                       dib_set_error(DIB_BADLEN_ERR);
               }
               break;

            case DIB_NVWR_CMD:
               if( (comm_rx_msg[RX_DATA_3+0] != 0x55)
                 || (comm_rx_msg[RX_DATA_3+1] != 0xAA) ){
                   comm_tx_msg[TX_DATA_3+0] = 0x01;   //  Fail - bad key code
                   comm_send_rsp(DIB_NVWR_RSP, 1);
               }
               else if (comm_rx_msg[RX_DLEN_2] >= 3) {  // must include 2xkey+addr
                   addr = comm_rx_msg[RX_DATA_3+2];  // starting addr
                   len = (comm_rx_msg[RX_DLEN_2]-3)/2;   // number of WORDS to write
                   n = RX_DATA_3+3;  // first DATA byte
                   for(i=0; i<len; i++){
                       if(addr > CONFIG_SIZE-1)
                           break;
                       sel = comm_rx_msg[n++];   // LSB
                       config[addr++] = BTOW(comm_rx_msg[n++], sel);
                   }
                   cfg_save();
                   // Note: Add verify check here...
                   comm_tx_msg[TX_DATA_3+0] = 0;     // success
                   comm_send_rsp(DIB_NVWR_RSP, 1);
               }
               break;


            case DIB_NVDEF_CMD:
               if( (comm_rx_msg[RX_DATA_3+0] != 0x55)
                 || (comm_rx_msg[RX_DATA_3+1] != 0xAA)
                 || (comm_rx_msg[RX_DLEN_2] < 2) ){
                   comm_tx_msg[TX_DATA_3+0] = 0x01;   //  Fail - bad key code
                   comm_send_rsp(DIB_NVDEF_RSP, 1);
               }
               else {
                   cfg_load_def();
                   // add verify check here..
                   comm_tx_msg[TX_DATA_3+0] = 0;     // success
                   comm_send_rsp(DIB_NVDEF_RSP, 1);
               }
               break;

            case DIB_DIBUPDATE_CMD:     // Get DIB Status cmd
               if (comm_rx_msg[RX_DLEN_2] < 2) {  // Must include data bytes - else ignore cmd
                   if((BYTE)config[CFG_ERR_ENB] & ERR_COMM_ENB)
                       dib_set_error(DIB_BADLEN_ERR);
                   break;
               }

               //
               // Byte 0: ES / Lock States:
               //    Bit 7 [0x80] = Update Enable, 1=Update states, 0=Ignore
               //    Bit 6 [0x40] = Reserved
               //    Bit 5 [0x20] = Reserved
               //    Bit 4 [0x10] = Reserved
               //    Bit 3 [0x08] = Lock Bypass, 1:Lock Bypassed, 0:Normal
               //    Bit 2 [0x04] = RUN mode: 0:Standby (loose timeout) 1:Run (tight timeout)
               //    Bit 1 [0x02] = System EStop State, 1:Stop, 0=Run
               //    Bit 0 [0x01] = System Lock State, 1:Lock, 0=Run
               if(comm_rx_msg[RX_DATA_3+0] & 0x80) {  // Update State Values?
                   dib_set_bypass(comm_rx_msg[RX_DATA_3+0] & 0x08);
                   dib_set_estop(comm_rx_msg[RX_DATA_3+0] & 0x02);
                   dib_set_lock(comm_rx_msg[RX_DATA_3+0] & 0x01);
                   if(comm_rx_msg[RX_DATA_3+0] & 0x04)
                       dib_comm_stat |= COMM_RUN;      // 1=RUN Mode
                   else
                       dib_comm_stat &= ~COMM_RUN;     // 0=Standby Mode
               }

               // Byte 1: Digital Output Levels:
               //    Bit 7 [0x80] = Update Enable, 1=Update outputs, 0=Ignore
               //    Bit 6 [0x40] = Reserved
               //    Bit 5 [0x20] = Reserved
               //    Bit 4 [0x10] = Reserved
               //    Bit 3 [0x08] = DOut 4, 0=Off (high), 1=On (low)
               //    Bit 2 [0x04] = DOut 3, 0=Off (high), 1=On (low)
               //    Bit 1 [0x02] = DOut 2, 0=Off (high), 1=On (low)
               //    Bit 0 [0x01] = DOut 1, 0=Off (high), 1=On (low)
               if(comm_rx_msg[RX_DATA_3+1] & 0x80) {  // Update State Values?
                   dib_set_dout(4, comm_rx_msg[RX_DATA_3+1] & 0x08);
                   dib_set_dout(3, comm_rx_msg[RX_DATA_3+1] & 0x04);
                   dib_set_dout(2, comm_rx_msg[RX_DATA_3+1] & 0x02);
                   dib_set_dout(1, comm_rx_msg[RX_DATA_3+1] & 0x01);
               }

               // Fall through to DIBSTAT
               // ....

            case DIB_GETSTAT_CMD:          // General Status
            case DIB_DIBSTAT_CMD:          // Get DIB Status cmd
               // Bytes 0/1: Device ID
               comm_tx_msg[TX_DATA_3+0] = LOWBYTE(config[CFG_DEV_ID]);
               comm_tx_msg[TX_DATA_3+1] = HIGHBYTE(config[CFG_DEV_ID]);

               // Byte 2: ES / Lock Status:
               //   Bit 7 [0x80] = SYS_ES, state of ES output to device, 0=Run (+24V present), 1=Stop
               //   Bit 6 [0x40] = LOC_ES, state of Local ES input from device, 0=Run (+24V present), 1=Stop
               //   Bit 5 [0x20] = DEV_ES, state of ES at device, 0=Run (relay on), 1=Stop (relay off)
               //   Bit 4 [0x10] = LOOP_ES, state of ES continuity loop, 0=Loop Open (not connected), 1=Loop closed (device connected)
               //   Bit 3 [0x08] = SYS_LOCK, state of System Lock going to device, 0=UnLock, 1=Lock
               //   Bit 2 [0x04] = LOC_LOCK, state of Local Lock from device, 0=UnLock, 1=Lock
               //   Bit 1 [0x02] = DEV_LOCK, state of System Lock at device, 0=UnLock, 1=Lock
               //   Bit 0 [0x01] = LOOP_LOCK, state of Lock continuity loop, 0=Loop Open (not connected), 1=Loop Closed (device connected)
               comm_tx_msg[TX_DATA_3+2] = dib_esl_stat;

               // Byte 3: Digital I/O Status:
               //   Bit 7 [0x80] = DOut 4, 0=Off (high), 1=On (low)
               //   Bit 6 [0x40] = DOut 3, 0=Off (high), 1=On (low)
               //   Bit 5 [0x20] = DOut 2, 0=Off (high), 1=On (low)
               //   Bit 4 [0x10] = DOut 1, 0=Off (high), 1=On (low)
               //   Bit 3 [0x08] = DIn 4, 0=Off (high), 1=On (low)
               //   Bit 2 [0x04] = DIn 3, 0=Off (high), 1=On (low)
               //   Bit 1 [0x02] = DIn 2, 0=Off (high), 1=On (low)
               //   Bit 0 [0x01] = DIn 1, 0=Off (high), 1=On (low)
               comm_tx_msg[TX_DATA_3+3] = dib_dio_stat;

               // Byte 4: DIB State:
               //   Bit 7 [0x80] = DIPSW4, 0=Off, 1=On
               //   Bit 6 [0x40] = DIPSW3, 0=Off, 1=On
               //   Bit 5 [0x20] = DIPSW2, 0=Off, 1=On
               //   Bit 4 [0x10] = DIPSW1, 0=Off, 1=On
               //   Bit 3 [0x08] = DIB State, bit 3
               //   Bit 2 [0x04] = DIB State, bit 2
               //   Bit 1 [0x02] = DIB State, bit 1
               //   Bit 0 [0x01] = DIB State, bit 0
               comm_tx_msg[TX_DATA_3+4] = (dib_state & 0x0F) | (dipsw << 4);

               // Byte 5: Comm Status:
               //   Bit 7 [0x80] = Comm Timout Occurred, 1=Timeout occurred since last clear cmd
               //   Bit 6 [0x40] = Reset Occurred, 1=DIB Reset Occurred since last clear cmd
               //   Bit 5 [0x20] = NV Defaults loaded, 1=NV Defaults were loaded since last clear cmd
               //   Bit 4 [0x10] = Reserved
               //   Bit 3 [0x08] = Reserved
               //   Bit 2 [0x04] = COMM_CFG, 1=CFG data sent
               //   Bit 1 [0x02] = COMM_ID, 1=ID Data sent
               //   Bit 0 [0x01] = COMM_OK, 1=Comm active, 0=Comm Idle (timeout)
               comm_tx_msg[TX_DATA_3+5] = dib_comm_stat;

               // Byte 6: DIB Error
               //   0 = No Error
               //   1 = CFG CRC Fault
               //   2 = CFG Defaults Loaded
               //   3 = Comm CRC error
               //   4 = Comm Bad Command error
               //   5 = Comm Bad Length error
               //   6 = Comm FIFO overrun error
               //   7 = Comm Timeout error
               //   8 = Not Ready in RUN error
               //   9 = EStop Cable Unplugged
               //  10 = Lock Cable Unplugged
               //  11 = Sys EStop Status Error
               //  12 = Sys Lock Status Error
               //  13 = CAN RX overrun error  (SIM ONLY)
               comm_tx_msg[TX_DATA_3+6] = dib_error;


#if ((BOARD == AMM)||(BOARD == ROB))
               // Byte 7: ELCC 24V Monitor (0-25.5V)
               comm_tx_msg[TX_DATA_3+7] = LOWBYTE(v24mon_volts);   // 0-25.5 V

               // Byte 8: AMM 24V Monitor (0-25.5V)
               comm_tx_msg[TX_DATA_3+8] = LOWBYTE(ammv24_volts);   // 0-25.5 V

               // Byte 9: Spare
               comm_tx_msg[TX_DATA_3+9] = 0;
#elif (USE_24VMON)  // most other boards
               // Byte 7: ELCC 24V Monitor (0-25.5V)
               comm_tx_msg[TX_DATA_3+7] = LOWBYTE(v24mon_volts);   // 0-25.5 V

               // Byte 8: Spare
               comm_tx_msg[TX_DATA_3+8] = 0;

               // Byte 9: Spare
               comm_tx_msg[TX_DATA_3+9] = 0;
#else   // all other boards
               // Spares
               comm_tx_msg[TX_DATA_3+7] = 0;
               comm_tx_msg[TX_DATA_3+8] = 0;
               comm_tx_msg[TX_DATA_3+9] = 0;
#endif  // AMM
               comm_send_rsp(DIB_DIBSTAT_RSP, 10);  // Get DIB Status response
               comm_tx_flg = 1;   // Flag that a DIB Status message was sent
               break;

            case DIB_DIBGETCFG_CMD:    // Get Config cmd
               // Bytes 0/1: Device ID
               comm_tx_msg[TX_DATA_3+0] = LOWBYTE(config[CFG_DEV_ID]);
               comm_tx_msg[TX_DATA_3+1] = HIGHBYTE(config[CFG_DEV_ID]);

               // Byte 2: E-Stop Capabilities
               //    Bit 7 [0x80] = Reserved
               //    Bit 6 [0x40] = Device requires reset to clear Local E-stop
               //    Bit 5 [0x20] = Device provides System E-Stop status
               //    Bit 4 [0x10] = Device requires System E-Stop
               //    Bit 3 [0x08] = Device can generate Local E-Stop #4
               //    Bit 2 [0x04] = Device can generate Local E-Stop #3
               //    Bit 1 [0x02] = Device can generate Local E-Stop #2
               //    Bit 0 [0x01] = Device can generate  Local E-Stop #1
               comm_tx_msg[TX_DATA_3+2] = LOWBYTE(config[CFG_CAPABILITIES]);

               // Byte 3: Lock Capabilities
               //    Bit 7 [0x80] = Reserved
               //    Bit 6 [0x40] = Reserved
               //    Bit 5 [0x20] = Reserved
               //    Bit 4 [0x10] = Reserved
               //    Bit 3 [0x08] = Device requires reset to clear Local Lock
               //    Bit 2 [0x04] = Device provides System Lock status
               //    Bit 1 [0x02] = Device requires System Lock
               //    Bit 0 [0x01] = Device can generate Local Lock
               comm_tx_msg[TX_DATA_3+3] = HIGHBYTE(config[CFG_CAPABILITIES]);

               // Byte 4/5: Reserved ID 1
               comm_tx_msg[TX_DATA_3+4] = LOWBYTE(config[CFG_ID_RESV1]);
               comm_tx_msg[TX_DATA_3+5] = HIGHBYTE(config[CFG_ID_RESV1]);

               // Bytes 6/7: Reserved ID 2
               comm_tx_msg[TX_DATA_3+6] = LOWBYTE(config[CFG_ID_RESV2]);
               comm_tx_msg[TX_DATA_3+7] = HIGHBYTE(config[CFG_ID_RESV2]);

                // Bytes 8-29: Device Name, ASCII String, 20 characters max
                //    (zero term if less than 20).  Field is 20 bytes regardless of string length
               comm_tx_msg[TX_DATA_3+8+0] = LOWBYTE(config[CFG_DEV_NAM]);
               comm_tx_msg[TX_DATA_3+8+1] = HIGHBYTE(config[CFG_DEV_NAM]);
               comm_tx_msg[TX_DATA_3+8+2] = LOWBYTE(config[CFG_DEV_NAM+1]);
               comm_tx_msg[TX_DATA_3+8+3] = HIGHBYTE(config[CFG_DEV_NAM+1]);
               comm_tx_msg[TX_DATA_3+8+4] = LOWBYTE(config[CFG_DEV_NAM+2]);
               comm_tx_msg[TX_DATA_3+8+5] = HIGHBYTE(config[CFG_DEV_NAM+2]);
               comm_tx_msg[TX_DATA_3+8+6] = LOWBYTE(config[CFG_DEV_NAM+3]);
               comm_tx_msg[TX_DATA_3+8+7] = HIGHBYTE(config[CFG_DEV_NAM+3]);
               comm_tx_msg[TX_DATA_3+8+8] = LOWBYTE(config[CFG_DEV_NAM+4]);
               comm_tx_msg[TX_DATA_3+8+9] = HIGHBYTE(config[CFG_DEV_NAM+4]);
               comm_tx_msg[TX_DATA_3+8+10] = LOWBYTE(config[CFG_DEV_NAM+5]);
               comm_tx_msg[TX_DATA_3+8+11] = HIGHBYTE(config[CFG_DEV_NAM+5]);
               comm_tx_msg[TX_DATA_3+8+12] = LOWBYTE(config[CFG_DEV_NAM+6]);
               comm_tx_msg[TX_DATA_3+8+13] = HIGHBYTE(config[CFG_DEV_NAM+6]);
               comm_tx_msg[TX_DATA_3+8+14] = LOWBYTE(config[CFG_DEV_NAM+7]);
               comm_tx_msg[TX_DATA_3+8+15] = HIGHBYTE(config[CFG_DEV_NAM+7]);
               comm_tx_msg[TX_DATA_3+8+16] = LOWBYTE(config[CFG_DEV_NAM+8]);
               comm_tx_msg[TX_DATA_3+8+17] = HIGHBYTE(config[CFG_DEV_NAM+8]);
               comm_tx_msg[TX_DATA_3+8+18] = LOWBYTE(config[CFG_DEV_NAM+9]);
               comm_tx_msg[TX_DATA_3+8+19] = HIGHBYTE(config[CFG_DEV_NAM+9]);
               comm_send_rsp(DIB_DIBGETCFG_RSP, 28);
               dib_comm_stat |= COMM_CFG;      // 1=DIB CFG data has been sent
               break;

            case DIB_DIBSETCFG_CMD:    // Set ID value cmd
               if( (comm_rx_msg[RX_DATA_3+0] != 0x55)
                 || (comm_rx_msg[RX_DATA_3+1] != 0xAA)
                 || (comm_rx_msg[RX_DLEN_2] < 30) ){
                   comm_tx_msg[TX_DATA_3+0] = 0x01;   //  Fail - bad key code
               }
               else {  // OK to update

                   // Bytes 2/3: Device ID, 16-bit ID Code
                   config[CFG_DEV_ID] = BTOW(comm_rx_msg[RX_DATA_3+3], comm_rx_msg[RX_DATA_3+2]);

                   // Byte 4: E-Stop Capabilities
                   //    Bit 7 [0x80] = Reserved
                   //    Bit 6 [0x40] = Device requires reset to clear Local E-stop
                   //    Bit 5 [0x20] = Device provides System E-Stop status
                   //    Bit 4 [0x10] = Device requires System E-Stop
                   //    Bit 3 [0x08] = Device can generate Local E-Stop #4
                   //    Bit 2 [0x04] = Device can generate Local E-Stop #3
                   //    Bit 1 [0x02] = Device can generate Local E-Stop #2
                   //    Bit 0 [0x01] = Device can generate  Local E-Stop #1
                   // Byte 5: Lock Capabilities
                   //    Bit 7 [0x80] = Reserved
                   //    Bit 6 [0x40] = Reserved
                   //    Bit 5 [0x20] = Reserved
                   //    Bit 4 [0x10] = Reserved
                   //    Bit 3 [0x08] = Device requires reset to clear Local Lock
                   //    Bit 2 [0x04] = Device provides System Lock status
                   //    Bit 1 [0x02] = Device requires System Lock
                   //    Bit 0 [0x01] = Device can generate Local Lock
                   config[CFG_CAPABILITIES] = BTOW(comm_rx_msg[RX_DATA_3+5], comm_rx_msg[RX_DATA_3+4]);

                   // Bytes 6/7: Reserved ID 1
                   config[CFG_ID_RESV1] = BTOW(comm_rx_msg[RX_DATA_3+7], comm_rx_msg[RX_DATA_3+6]);

                   // Bytes 6/7: Reserved ID 1
                   config[CFG_ID_RESV2] = BTOW(comm_rx_msg[RX_DATA_3+9], comm_rx_msg[RX_DATA_3+8]);

                   // Bytes 10-29: Device Name, ASCII String, 20 characters max
                   config[CFG_DEV_NAM] = BTOW(comm_rx_msg[RX_DATA_3+11], comm_rx_msg[RX_DATA_3+10]);
                   config[CFG_DEV_NAM+1] = BTOW(comm_rx_msg[RX_DATA_3+13], comm_rx_msg[RX_DATA_3+12]);
                   config[CFG_DEV_NAM+2] = BTOW(comm_rx_msg[RX_DATA_3+15], comm_rx_msg[RX_DATA_3+14]);
                   config[CFG_DEV_NAM+3] = BTOW(comm_rx_msg[RX_DATA_3+17], comm_rx_msg[RX_DATA_3+16]);
                   config[CFG_DEV_NAM+4] = BTOW(comm_rx_msg[RX_DATA_3+19], comm_rx_msg[RX_DATA_3+18]);
                   config[CFG_DEV_NAM+5] = BTOW(comm_rx_msg[RX_DATA_3+21], comm_rx_msg[RX_DATA_3+20]);
                   config[CFG_DEV_NAM+6] = BTOW(comm_rx_msg[RX_DATA_3+23], comm_rx_msg[RX_DATA_3+22]);
                   config[CFG_DEV_NAM+7] = BTOW(comm_rx_msg[RX_DATA_3+25], comm_rx_msg[RX_DATA_3+24]);
                   config[CFG_DEV_NAM+8] = BTOW(comm_rx_msg[RX_DATA_3+27], comm_rx_msg[RX_DATA_3+26]);
                   config[CFG_DEV_NAM+9] = BTOW(comm_rx_msg[RX_DATA_3+29], comm_rx_msg[RX_DATA_3+28]);

                   // Update CRC for ID Block
                   config[CFG_ID_CRC] = cfg_calc_crc(CFG_ID_BLOCK, CFG_ID_CRC);

                   cfg_save();

                   // Note: Add verify check here...
                   comm_tx_msg[TX_DATA_3+0] = 0;     // success

               }
               comm_send_rsp(DIB_DIBSETCFG_RSP, 1);
               break;


            case DIB_RUNBOOT_CMD:
               if( (comm_rx_msg[RX_DATA_3+0] != 0x55)
                 || (comm_rx_msg[RX_DATA_3+1] != 0xAA)
                 || (comm_rx_msg[RX_DLEN_2] < 2) ){
                   comm_tx_msg[TX_DATA_3+0] = 0x01;   //  Fail - bad key code
                   comm_send_rsp(DIB_RUNBOOT_RSP, 1);
               }
               else { // OK to RUN
                   comm_tx_msg[TX_DATA_3+0] = 0x00;   //  success
                   comm_send_rsp(DIB_RUNBOOT_RSP, 1);
                   do_debug_exit();    // return to BOOTLOADER
               }
               break;

            case DIB_CLRSTAT_CMD:
                // Clear Status flags
                dib_error = DIB_NO_ERROR;
                dib_comm_stat &= ~(COMM_TMOUT_EVT+RST_EVT+NVDEV_EVT);
                comm_tx_msg[TX_DATA_3+0] = 0x00;   //  success
                comm_send_rsp(DIB_CLRSTAT_RSP, 1);
                break;

            default:
               // Ignore all other command types (no response)
               break;
        }  // end switch(cmd_type)

cmd_done:  // jump here if cmd is bad..

        STAT_LED_N = 1;   // STAT LED = Off
        len = 0;   // bogus statement to avoid compiler error?
    }  // endif rx_ready

}

/*
|-------------------------------------------------------------------------
|   COMM_SEND_RSP()  -  Send a response message to Master
|
|   This routine will send a response message to the Master.
|
|
|   The Response Message to send must be pass in the global buffer as follows:
|       BYTE comm_tx_msg[DIB_TX_SIZ];
|
|       [0] = StartByte 01H (SOH)
|       [1] = Response Type  (per protocol)
|       [2] = Number of Data Bytes to follow (0..60)
|       [3] = Data Byte #1  (if used)
|       ..
|       [N-2] = Data Byte #x (if used)
|       [N-1] = CRC LSB, low byte of 16-bit CRC
|       [N] = CRC MSB, high byte of 16-bit CRC
|   The StartByte and CRC codes will be added by this routine.
|
|   A success code is returned:
|        DIB_OK = 0 = OK, command was successful
|        {others}
|
|
|--------------------------------------------------------------------------
*/
void comm_send_rsp(BYTE DIB_rsp, BYTE siz)
{
    BYTE i;
    BYTE len;


    SFRPAGE = ACTIVE_PAGE;   /* page 0 */
    comm_tx_msg[0] = 0x05;   // Start Byte ENQ
    comm_tx_msg[1] = DIB_rsp;
    comm_tx_msg[2] = siz;

    // Compute CRC (for now use simple checksum)
    comm_crc = 0;
    len = comm_tx_msg[2] + 5;   // Total number of bytes to send
    if(len > DIB_TX_SIZ)   // make sure we don't overrun buffer
        len = DIB_TX_SIZ;
#if COMM_USE_CRC
    for(i=0; i<len-2; i++)
        calc_crc(comm_tx_msg[i]);
#else  // use simple checksum
    for(i=0; i<len-2; i++){
        comm_crc += comm_tx_msg[i];
    }
#endif

    comm_tx_msg[len-2] = LOWBYTE(comm_crc);
    comm_tx_msg[len-1] = HIGHBYTE(comm_crc);


    // Place Transceiver in TX mode
    RE_N = 1;    // disable RX mode
    DE = 1;      // enable driver

    // Delay one character Time
    for(i=0; i<21; i++){  // delay 20 1/2 serial bit times...
        TF1 = 0;
        while(!TF1){};
    }

    // Now Send Message
    for(i=0; i<len; i++){
        comm_tx(comm_tx_msg[i]);
    }

    // Wait for last character to finishing sending
    // then disable TX mode.
    // We have a requirement that the TX enable be released no later than
    // one character time after the last bit is sent.
    // Note:  We must be careful to either not allow interrupts
    //        here which could delay when the TX_ENB is released
    //        (or make sure interrupts are faster than 1 character time).
    while (comm_tx_busy){};    // wait until previous character is sent
    DE = 0;
    RE_N = 0;    // RX mode



}

/*
|-------------------------------------------------------------------------
|  COMM_TX() - send char to Master
|
|  Note:  The RS485 Transceiver must be setup for Transmit mode
|         before coming here.
|--------------------------------------------------------------------------
*/
char comm_tx(char c)  {

    SFRPAGE = ACTIVE_PAGE;   /* page 0 */
    // use simple polled mode
    while(comm_tx_busy){};    // wait until previous character is sent
    comm_tx_busy = 1;         // will be cleared by ISR after sending...
    return (SBUF0 = c);     // (0) Send BYTE
}

/*
|--------------------------------------------------------------------
|   COMM_UART0_ISR()  -   UART0 interrupt service routine
|
|   This routine is executed when a new character is received.
|   Receive messages are stored in a buffer and once the
|   entire message is received, a ready flag is set.
|
|   For TX characters, we do simple busy bit update.   Note we
|   don't really use interrupts for TX, but chip hasn't seperate
|   interrupt enables for RX and TX.
|
|   Receive data utilizes 3 byte FIFO.  Note: if byte is received
|   when FIFO is full, then FIFO overrun flag is set, byte is
|   dropped.   Overrun flag must be cleared, otherwise FIFO will
|   be frozen.
|--------------------------------------------------------------------
*/
void sio0_isr(void) interrupt 4   /* vector at 0x0023 */
{
    BYTE rx_char;

    UART_BLIP = 1;

    // NOTE: ISR automatically sets SFRPAGE = ACTIVE_PAGE;  /* Default SFR page (0) */

    if(RI0) {   // Receive Character Ready
        RI0 = 0;   // (all SCON.0)
        rx_char = SBUF0;   // get character just received
        if(comm_rx_cnt == 0){   /* (0) are we looking for start byte? */
            if(rx_char == DIB_SOH_01){  // Is this correct start byte?
                comm_rx_msg[0] = rx_char;
                comm_rx_size = 5;   // minimum message size
                comm_rx_cnt = 1;
//                V34_BLIP = 1;
            }
            // else ignore character
        }
        else {  // message already started
            comm_rx_msg[comm_rx_cnt] = rx_char;
            comm_rx_cnt++;
            if(comm_rx_cnt == 3){
               comm_rx_size += rx_char;  // add data size to message length
            }
            else if(comm_rx_cnt == comm_rx_size){  // message complete?
                comm_rx_rdy = 1;  // done flag
                comm_rx_cnt = 0;
            }
        }
    }

    // Here after sending character - clear busy flag
    if(TI0){    // SCON.1 (all)
        TI0 = 0;
        comm_tx_busy = 0;
    }

    if(OVR0){   // RX FIFO overrun
        // Not sure why but we need to clear OVR0 flag otherwise
        // FIFO will not accept any new characters!
        OVR0 = 0;
        if((BYTE)config[CFG_ERR_ENB] & ERR_COMM_ENB)
            dib_set_error(DIB_FIFO_ERR);
    }

    UART_BLIP = 0;

}




/* end comm.c */