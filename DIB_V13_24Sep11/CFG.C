/*
|=========================================================================
|
|  CFG.C
|
|  Config Routines.  These routines provide a mechanism for
|  non-volatile storage and control of configuration items.
|
|  Routines in this module:
|    CFG_SAVE()  -  save CONFIG[] to FLASH memory
|    CFG_INIT()  -  initialize CONFIG[] array from FLASH
|    CFG_LOAD_DEF()  - load NV Defaults
|
|=========================================================================
*/

#include <stdio.h>
#include "compiler_defs.h"    // Compiler macros
#include "C8051F500_defs.h"   // Register Defines

#include "dib.h"

#define  CFG_C
#include "cfg.h"
#undef   CFG_C




/*
|--------------------------------------------------------------------
|   CFG_SAVE()  -  save CONFIG[] to FLASH memory
|
|   This value will copy all values in the config[] array into
|   Flash memory.   The flash sector is first erased, and then
|   all values are copied.
|
|   Note: This routine requires approx 20msec to complete and
|   interrupts are disabled during operation.
|--------------------------------------------------------------------
*/
void cfg_save(void)
{
    BYTE i;     /* must be internal data (non-xdata)! */
    BYTE j;
    bit old_ea;

//    P2_4_BLIP = 1;

    SFRPAGE = ACTIVE_PAGE;  /* Default SFR page (0) */




    /* First Erase 512byte data sector */
    old_ea = EA;    /* save interrupt enable state */
    EA = 0;   /* hold off interrupts during this wildness */

#if ENB_VMON_FIX
    VDM0CN = 0xA0;    /* VDMEN = 1, VDMLVL=1 Vrst-high=2.3V  */
#endif



    FLSCL = 0x00;   /* (all) Flash timing for <=25mhz */
    PSCTL = 0x03;   /* (0) PSEE=1, PSWE=1 - enable Erase */
    FLKEY = 0xA5;   /* (all) unlock key #1 */
    FLKEY = 0xF1;   /* (all) unlock key #2 */
    cfg_dat_wr[0] = 0x00;   /* dummy write to initiate sector erase */
    PSCTL = 0x01;   /* (0) disable flash erase, allow flash write */

    /* copy all values from config[] into FLASH sector */

    i = 0;  /* WORD index */
    j = 0;  /* BYTE index */
    for(i=0; i<CONFIG_SIZE; i++){
        // Caution! - here we can read normal xdata locations (i.e. config[])
        // but writes are directed to flash instead of xdata.  These
        // memories overlap in this mode.
        // Note: values must be written a BYTE at a time because of
        //       lock sequence requirements.
        if(config[i] != 0xFFFF){
            FLKEY = 0xA5;   /* (all) unlock key #1 */
            FLKEY = 0xF1;   /* (all) unlock key #2 */
            cfg_dat_wr[j++] = (BYTE)(config[i] >> 8);     /* high BYTE */

            FLKEY = 0xA5;   /* (all) unlock key #1 */
            FLKEY = 0xF1;   /* (all) unlock key #2 */
            cfg_dat_wr[j++] = (BYTE)(config[i] & 0xFF);   /* LOW byte */
        }
        else
            j+=2;
    }

    PSCTL = 0x00;    /* (0) disable flash writes */

#if ENB_VMON_FIX
    VDM0CN = 0x80;    /* VDMEN = 1, VDMLVL=0 Vrst-low=1.75V  */
#endif

    EA = old_ea;     /* restore original EA state */

//    P2_4_BLIP = 0;

}


/*
|--------------------------------------------------------------------
|  CFG_INIT()  -  initialize CONFIG[] array from FLASH
|
|  This routine is called once at system startup and will copy
|  all values in a FLASH sector into a working configuration
|  array:  config[].
|
|--------------------------------------------------------------------
*/
void cfg_init(void)
{
    BYTE i;

    /* copy all values from FLASH sector into XDATA array */
    for(i=0; i<CONFIG_SIZE; i++){
        /* Note: flash array is in CODE space */
        config[i] = cfg_dat_rd[i];
    }

    /* If CFG Version is older - force autoload of all defaults */
    if(config[CFG_VERS] < cfg_def[CFG_VERS]){
        cfg_load_def();
    }

    /* Verify CRC is OK */
    cfg_calc_crc(CFG_ID_BLOCK, CFG_ID_CRC);
    if(config[CFG_ID_CRC] != crc_val){
        if((BYTE)config[CFG_ERR_ENB] & ERR_CFG_ENB)
            dib_set_error(DIB_CFG_CRC_ERR);
    }


}


/*
|--------------------------------------------------------------------
|  CFG_LOAD_DEF()  - load NV Defaults
|--------------------------------------------------------------------
*/
void cfg_load_def(void)
{
    BYTE addr;

    for(addr=0; addr<CONFIG_SIZE-1; addr++)  /* all except SERNO */
           config[addr] = cfg_def[addr];

    // Update CRC for ID Block
    config[CFG_ID_CRC] = cfg_calc_crc(CFG_ID_BLOCK, CFG_ID_CRC);

    cfg_save();  /* copy to FLASH sector */

    // flag that defaults were loaded
    dib_comm_stat |= NVDEV_EVT;
    if((BYTE)config[CFG_ERR_ENB] & ERR_CFG_ENB)
        dib_set_error(DIB_CFG_DEF_ERR);
}

/*
|----------------------------------------------------------------------
|   CFG_CALC_CRC() - compute CRC for INFO pages
|----------------------------------------------------------------------
*/
WORD cfg_calc_crc(BYTE start, BYTE end)
{
    BYTE i;

    // Compute CRC
    crc_val = 0;
    for(i=start; i<end; i++){
        calc_crc(config[i]);
    }

    return(crc_val);
}


/* end cfg.c */