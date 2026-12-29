/* SPDX-License-Identifier: MIT */
/* pdp11_sdio.c - a SIMH device that models the register interface of wb_sdio (lib/wb_sdio, the ZipCPU SDIO controller behind a 16-bit bridge) and an SD card
   (SDHC, block addressed) kept in a file: the software model on which the RT-11 handler SD.SYS is developed (docs/rt11_sd.md, tools/simh/README.md).

   What it models (docs/sdcard.md, lib/wb_sdio/rtl/wb_sdio.v, lib/soc/tst/sdlib.s):
   - 16 registers of 32 bits at 17777400, two words each (low half at +0, high half at +2): a write of the low half is latched, the write of the high half does the
     32-bit write; the read of the low half does the 32-bit read (the FIFO advances), the read of the high half returns the upper half of that read. The CSR is the word at +074
     (bit 7 INT, write 1 clears; bit 6 IE; bit 5 ERR, read only): served at once, it does not touch the 32-bit sequence.
   - CMD (0), ARG (4), FIFOA (010), PHY (020): command word with ERR (bit 15, clears the latched error and lets the command run), CMD (bit 6), reply type R1 / R2 / R1B (bits 9:8),
     WRITE (10), MEM (11), bit 7 resets the FIFO pointers; the status: bit 14 command busy, bit 11 memory busy, bit 15 ERR, high half bit 4 (bit 20) card busy, bit 6 (bit 22) transfer error.
   - Cards: CMD0, 8 (echo), 55 / ACMD41 (OCR C0FF8000 after a few tries; the R3 reply latches ERR as the real controller does), 2 (CID to FIFOA), 3 (RCA in the high half of ARG),
     7 (R1B), 13 (an RCA other than the card's: no answer, the timeout error), 17 (the block to FIFOA), 24 (the block from FIFOA, card busy phase at the end).
   - Time: a command is busy for CMD_DELAY events, a write has a card busy phase of WR_BUSY events after the data. INT is set when a command is done, a read has arrived, an error occurred;
     for a write when the card is released (what the board shows: docs/sdcard.md, "the card busy phase").
   - Interrupt: BR5, vector 0200 (a fixed vector), when INT and IE (the rising edge, and the write that sets IE while INT is set).
   - The copy engine (lib/wb_sdio COPY = 1, docs/wb-sdcopy.md): CPADR (register 12, 17777460 / 62), CPCNT (13, 17777464), CPCTL (14, 17777470, write: bit 0 GO, bit 1 FIFOB) and
     CPSTA (the high half of 14, 17777472: bit 15 BUSY, 14 DONE, 13 ERR; write 1 to bit 14 / 13 clears), CSR bit 4 CPINT (set when a copy ends, DONE or ERR; write 1 clears; IE enables the
     interrupt). A copy reads count (0 = 256) words of 32 bits from FIFOA / FIFOB (as FIFOAS: the first byte of the card in the lowest byte) and stores them to memory at CPADR, low half
     first, one double word per CPDELAY events (a second unit of the device), while the CPU goes on. ERR: GO, CPADR or CPCNT written while BUSY (the copy goes on), a write of CMD or a
     read of a FIFO register while BUSY (the copy goes on), an address in the I/O page (the copy stops, nothing is written there) or beyond the memory (the bus timeout of the board).
     The registers are not touched by the other 32-bit accesses, as the CSR. INIT (the RESET instruction) stops a copy and clears DONE, ERR and CPINT.
   Test hooks (registers of the device, SHOW / DEPOSIT / SET): FAILN (the next n data commands (17 / 24) end with the timeout error), FAILSKIP (let n data commands pass before that),
   BADCRC (n: the next n reads set the transfer error bit 22 instead), NCMD, NRD, NWR (counters), LASTCMD. The card is the file attached to SDIO (ATTACH SDIO card.img); a read past the
   end of the file returns zeros, a write past its end extends it. SIMH writes nothing to the file unless the guest writes (a copy of the image: ATTACH -R makes it read only, and then a write is an error).
*/

#include "pdp11_defs.h"

#define IOLN_SDIO       0100
#define SDIO_VEC        0200

#define CMD_DELAY       20                              /* events a command is busy */
#define RD_DELAY        60                              /* ... a read: the data arrive */
#define WR_DELAY        80                              /* ... a write: the data go out */
#define WR_BUSY         400                             /* the card busy phase of a write */
#define CP_DELAY        2                               /* events per double word of a copy (SDIO CPDELAY) */

#define F_ERR           0100000
#define F_CMDBIT        0000100
#define F_RST           0000200
#define F_RTYPE         0001400                         /* bits 9:8 */
#define F_WRITE         0002000
#define F_MEM           0004000
#define S_CMDBUSY       0040000
#define S_MEMBUSY       0004000
#define SH_CARDBUSY     0000020                         /* high half, bit 20 */
#define SH_XFERR        0000100                         /* high half, bit 22 */
#define SH_ACK          0002000                         /* high half, bit 26 */

#define SDC_INT         0000200
#define SDC_IE          0000100
#define SDC_ERR         0000040
#define SDC_CP          0000020                         /* CPINT */

#define CS_IDLE         0
#define CS_CMD          1
#define CS_RDDATA       2
#define CS_WRDATA       3
#define CS_WRBUSY       4
#define CS_MBLK         5                               /* a block of a CMD18 stream is on its way into a FIFO */
#define F_FIFOB         0010000                         /* bit 12 of a MEM-only command: the block goes to FIFOB */
#define PHY_SHDN        0100000                         /* bit 15 of the PHY register: the clock stops between the blocks (needed for CMD18) */

uint32 sdio_reg[16];                                    /* 0 CMD (status part), 1 ARG, 4 PHY */
uint32 sdio_cmdw = 0;                                   /* the command word as written */
uint32 sdio_stat = 0;                                   /* the status bits that the model keeps */
uint32 sdio_arg = 0;
uint32 sdio_phy = 0;
uint32 sdio_csr_int = 0, sdio_csr_ie = 0;
uint32 sdio_err = 0;                                    /* the latched ERR (bit 15) */
uint32 sdio_xferr = 0;
uint32 sdio_cardbusy = 0;
uint32 sdio_wlo = 0, sdio_wlo_valid = 0;                /* the latched low half of a write */
uint32 sdio_rd32 = 0;                                   /* the 32 bit read of the low half */
uint8  sdio_fifo[512];
int32  sdio_wptr = 0, sdio_rptr = 0;
uint8  sdio_fifob[512];                                 /* FIFOB: the odd blocks of a CMD18 stream */
int32  sdio_rptrb = 0;
t_bool sdio_mstream = FALSE;                            /* a CMD18 stream is open (until CMD12) */
uint32 sdio_mlba = 0;                                   /* the next block of the stream */
uint32 sdio_nrd18 = 0, sdio_nstop = 0, sdio_nmblk = 0;  /* CMD18, CMD12, blocks of the streams after the first */
uint32 sdio_cp_adr = 0;                                 /* the byte address of the next word of the copy (22 bits, even) */
uint32 sdio_cp_rem = 0;                                 /* double words left */
uint32 sdio_cp_fb = 0;                                  /* FIFOB selected */
uint32 sdio_cp_cnt = 0;                                 /* CPCNT as written (0 = 256) */
uint32 sdio_cp_busy = 0, sdio_cp_done = 0, sdio_cp_err = 0, sdio_csr_cp = 0;
uint32 sdio_cp_delay = CP_DELAY;
int32  sdio_cpfailn = 0, sdio_cpfailskip = 0;            /* test hook: the next n copies (after cpfailskip of them) stop with ERR in the middle */
uint32 sdio_cp_bad = 0;                                 /* this copy fails at the double word sdio_cp_badat */
uint32 sdio_cp_badat = 0;
uint32 sdio_ncp = 0, sdio_ncpw = 0, sdio_ncperr = 0;    /* copies started, double words stored, ERR events */
uint32 sdio_state = CS_IDLE;
uint32 sdio_powered = 0;
uint32 sdio_cmdok = 0, sdio_cmdto = 0;                  /* r_cmd_ecode: 1 the answer came, 2 timeout */
uint32 sdio_rca = 0x0001, sdio_selected = 0, sdio_prev55 = 0, sdio_acmd41_n = 0;
uint32 sdio_ready_tries = 3;
int32  sdio_failn = 0, sdio_failskip = 0, sdio_badcrc = 0;
uint32 sdio_ncmd = 0, sdio_nrd = 0, sdio_nwr = 0, sdio_lastcmd = 0;
uint32 sdio_cur = 0;                                    /* the command in progress */
uint32 sdio_cur_w = 0;
t_bool sdio_cur_fail = FALSE;
t_bool sdio_cmdfail = FALSE;                            /* the last command got no answer: CMD bit 6 stays set (814D on the board) */
t_bool sdio_cur_xf = FALSE;
uint32 sdio_cur_lba = 0;

DEVICE sdio_dev;
t_stat sdio_rd (int32 *data, int32 PA, int32 access);
t_stat sdio_wr (int32 data, int32 PA, int32 access);
t_stat sdio_svc (UNIT *uptr);
t_stat sdio_cp_svc (UNIT *uptr);
t_stat sdio_reset (DEVICE *dptr);
t_stat sdio_attach (UNIT *uptr, CONST char *cptr);
t_stat sdio_detach (UNIT *uptr);
static void sdio_update_int (void);

static DIB sdio_dib = {
    IOBA_SDIO, IOLN_SDIO, &sdio_rd, &sdio_wr,
    1, IVCL (SDIO), SDIO_VEC, {NULL}
    };

static UNIT sdio_units[] = {
    { UDATA (&sdio_svc, UNIT_ATTABLE + UNIT_DISABLE, 0), CMD_DELAY },
    { UDATA (&sdio_cp_svc, UNIT_DIS, 0), 1 }                    /* the copy engine */
    };
#define sdio_unit       (sdio_units[0])
#define sdio_cp_unit    (sdio_units[1])

static REG sdio_reg_tab[] = {
    { ORDATAD (CMDW, sdio_cmdw, 32, "last command word written") },
    { ORDATAD (ARG, sdio_arg, 32, "argument / reply") },
    { ORDATAD (PHY, sdio_phy, 32, "PHY register") },
    { ORDATAD (INT, sdio_csr_int, 1, "CSR INT") },
    { ORDATAD (IE, sdio_csr_ie, 1, "CSR IE") },
    { ORDATAD (ERR, sdio_err, 1, "latched ERR") },
    { ORDATAD (CPADR, sdio_cp_adr, 22, "copy engine: byte address of the next word") },
    { DRDATAD (CPREM, sdio_cp_rem, 9, "copy engine: double words left") },
    { ORDATAD (CPFB, sdio_cp_fb, 1, "copy engine: FIFOB selected") },
    { ORDATAD (CPBUSY, sdio_cp_busy, 1, "copy engine BUSY") },
    { ORDATAD (CPDONE, sdio_cp_done, 1, "copy engine DONE") },
    { ORDATAD (CPERR, sdio_cp_err, 1, "copy engine ERR") },
    { ORDATAD (CPINT, sdio_csr_cp, 1, "CSR CPINT") },
    { DRDATAD (CPDELAY, sdio_cp_delay, 16, "events per double word of a copy") },
    { DRDATAD (CPFAILN, sdio_cpfailn, 16, "the next n copies stop with ERR in the middle") },
    { DRDATAD (CPFAILSKIP, sdio_cpfailskip, 16, "copies that pass before CPFAILN starts") },
    { DRDATAD (NCP, sdio_ncp, 32, "copies started") },
    { DRDATAD (NCPW, sdio_ncpw, 32, "double words stored by the copy engine") },
    { DRDATAD (NCPERR, sdio_ncperr, 32, "ERR events of the copy engine") },
    { ORDATAD (STATE, sdio_state, 3, "card state machine") },
    { DRDATAD (FAILN, sdio_failn, 16, "the next n data commands end with the timeout error") },
    { DRDATAD (FAILSKIP, sdio_failskip, 16, "data commands that pass before FAILN starts") },
    { DRDATAD (BADCRC, sdio_badcrc, 16, "the next n reads set the transfer error bit") },
    { DRDATAD (NCMD, sdio_ncmd, 32, "commands") },
    { DRDATAD (NRD, sdio_nrd, 32, "blocks read (CMD17)") },
    { DRDATAD (NWR, sdio_nwr, 32, "blocks written (CMD24)") },
    { DRDATAD (NRD18, sdio_nrd18, 32, "CMD18 commands") },
    { DRDATAD (NSTOP, sdio_nstop, 32, "CMD12 commands") },
    { DRDATAD (NMBLK, sdio_nmblk, 32, "blocks of CMD18 streams after the first one (the MEM-only commands)") },
    { ORDATAD (LASTCMD, sdio_lastcmd, 8, "index of the last command") },
    { NULL }
    };

static MTAB sdio_mod[] = {
    { 0 }
    };

DEVICE sdio_dev = {
    "SDIO", &sdio_unit, sdio_reg_tab, sdio_mod,
    2, 8, 31, 1, 8, 8,
    NULL, NULL, &sdio_reset,
    NULL, &sdio_attach, &sdio_detach,
    &sdio_dib, DEV_DISABLE | DEV_DIS | DEV_UBUS | DEV_QBUS, 0,
    NULL, NULL, NULL, NULL, NULL, NULL,
    NULL
    };

static uint32 sdio_q = 0;                               /* INT & IE as it was: irq_o is a pulse on the rising edge, wb_soc latches it until the vector is taken */

static void sdio_update_int (void)
{
uint32 now = (sdio_csr_int || sdio_csr_cp) && sdio_csr_ie;
if (now && !sdio_q)
    SET_INT (SDIO);                                     /* clearing INT or IE later does NOT withdraw a request that is latched, as on the board */
sdio_q = now;
}

static void sdio_set_int (void)                         /* a pulse of the controller: INT is set; the request goes out when IE is set */
{
sdio_csr_int = 1;
sdio_update_int ();
}


static void sdio_cp_event (void)                        /* the end of a copy, or an error: CPINT */
{
sdio_csr_cp = 1;
sdio_update_int ();
}

static void sdio_cp_error (void)                        /* ERR (the copy goes on unless the caller stops it) */
{
sdio_cp_err = 1;
sdio_ncperr++;
sdio_cp_event ();
}

static uint32 sdio_read32 (int reg);

static t_bool sdio_cp_store (uint16 w)                  /* one word to the memory; FALSE: the I/O page or no memory (the engine stops with ERR) */
{
uint32 pa = sdio_cp_adr & 017777776;
if (pa >= IOPAGEBASE || pa >= MEMSIZE)
    return FALSE;
M[pa >> 1] = w;
sdio_cp_adr = (pa + 2) & 017777776;
return TRUE;
}

t_stat sdio_cp_svc (UNIT *uptr)                         /* one double word per event */
{
uint32 w = sdio_read32 (sdio_cp_fb ? 3 : 2);            /* as FIFOAS / FIFOBS: the first byte of the card in the lowest byte */
w = (w >> 24) | ((w >> 8) & 0xFF00) | ((w << 8) & 0xFF0000) | (w << 24);
if ((sdio_cp_bad && sdio_cp_rem == sdio_cp_badat) || !sdio_cp_store (w & 0xFFFF) || !sdio_cp_store ((w >> 16) & 0xFFFF)) {
    sdio_cp_busy = 0;
    sdio_cp_rem = 0;
    sdio_cp_error ();
    return SCPE_OK;
    }
sdio_ncpw++;
if (--sdio_cp_rem == 0) {
    sdio_cp_busy = 0;
    sdio_cp_done = 1;
    sdio_cp_event ();
    }
else
    sim_activate (&sdio_cp_unit, sdio_cp_delay ? sdio_cp_delay : 1);
return SCPE_OK;
}

static void sdio_cp_go (uint32 data)
{
if (sdio_cp_busy) {
    sdio_cp_error ();
    return;
    }
sdio_cp_fb = (data >> 1) & 1;
sdio_cp_bad = 0;
if (sdio_cpfailskip > 0)
    sdio_cpfailskip--;
else if (sdio_cpfailn > 0) {
    sdio_cpfailn--;
    sdio_cp_bad = 1;
    sdio_cp_badat = (sdio_cp_cnt ? sdio_cp_cnt : 256) / 2;        /* in the middle of the block */
    }
sdio_cp_done = 0;
sdio_cp_busy = 1;
sdio_cp_rem = sdio_cp_cnt ? sdio_cp_cnt : 256;
sdio_ncp++;
sim_activate (&sdio_cp_unit, sdio_cp_delay ? sdio_cp_delay : 1);
}

static t_stat sdio_cp_rd (int reg, int hi, int32 *data)
{
*data = 0;
if (reg == 12)
    *data = hi ? ((sdio_cp_adr >> 16) & 077) : (sdio_cp_adr & 0177776);
else if (reg == 14)
    *data = hi ? ((sdio_cp_busy ? 0100000 : 0) | (sdio_cp_done ? 0040000 : 0) | (sdio_cp_err ? 0020000 : 0)) : (sdio_cp_fb << 1);
return SCPE_OK;                                         /* CPCNT reads 0 */
}

static void sdio_cp_wr (int reg, int hi, int32 data, int32 access, int32 PA)
{
int sel0 = (access != WRITEB) || ((PA & 1) == 0);
int sel1 = (access != WRITEB) || ((PA & 1) != 0);
if (reg == 12 || reg == 13) {
    if (sdio_cp_busy) {
        sdio_cp_error ();                               /* ignored */
        return;
        }
    if (reg == 12) {
        if (hi)
            sdio_cp_adr = (sdio_cp_adr & 0177776) | ((data & 077) << 16);
        else
            sdio_cp_adr = (sdio_cp_adr & ~0177776) | (data & 0177776);
        }
    else if (!hi)
        sdio_cp_cnt = data & 0377;
    return;
    }
if (!hi) {
    if (sel0 && (data & 1))
        sdio_cp_go (data);
    }
else if (sel1) {
    if (data & 040000)
        sdio_cp_done = 0;
    if (data & 020000)
        sdio_cp_err = 0;
    }
}

static void sdio_cp_viol (void)                         /* a CPU access that disturbs the read pointer while the engine uses it */
{
if (sdio_cp_busy)
    sdio_cp_error ();
}

static void sdio_cp_init (void)                         /* INIT (the RESET instruction) */
{
sim_cancel (&sdio_cp_unit);
sdio_cp_busy = 0;
sdio_cp_done = 0;
sdio_cp_err = 0;
sdio_csr_cp = 0;
sdio_cp_rem = 0;
}

static uint32 sdio_status_low (void)
{
/* what the board shows (docs/sdcard.md, the trace of a write): while the command runs 4D58 (command busy, memory busy, write, R1, CMD bit 6, index);
   command done, memory busy still 0D18; memory idle 0518; all done 0118: the reply type and the index stay */
uint32 v = sdio_cmdw & (F_RTYPE | 077);
if (sdio_state == CS_CMD)
    v |= S_CMDBUSY | F_CMDBIT;
if ((sdio_state == CS_CMD || sdio_state == CS_RDDATA || sdio_state == CS_WRDATA || sdio_state == CS_MBLK) && (sdio_cmdw & F_MEM))
    v |= S_MEMBUSY;
if ((sdio_state == CS_CMD || sdio_state == CS_WRDATA || sdio_state == CS_WRBUSY) && (sdio_cmdw & F_WRITE))
    v |= F_WRITE;
if (sdio_err)
    v |= F_ERR;
if (sdio_err && sdio_cmdfail)
    v |= F_CMDBIT;
return v & 0177777;
}

static uint32 sdio_status_high (void)
{
uint32 v = (sdio_cmdw >> 16) & SH_ACK;
if (sdio_cardbusy)
    v |= SH_CARDBUSY;
if ((sdio_unit.flags & UNIT_ATT) == 0)
    v |= 0010;                                          /* bit 19: no card */
if (sdio_cmdto)
    v |= 2;                                             /* bits 17:16 = 2: timeout */
else if (sdio_cmdok)
    v |= 1;                                             /* = 1: the answer arrived */
if (sdio_xferr)
    v |= SH_XFERR;
return v & 0177777;
}

static uint32 sdio_read32 (int reg)
{
uint32 w;
switch (reg) {
    case 0:                                             /* CMD */
        return (sdio_status_high () << 16) | sdio_status_low ();
    case 1:                                             /* ARG */
        return sdio_arg;
    case 2:                                             /* FIFOA: the next word of the block, the first byte of the card in the top byte */
        w = ((uint32) sdio_fifo[sdio_rptr & 511] << 24) | ((uint32) sdio_fifo[(sdio_rptr + 1) & 511] << 16) |
            ((uint32) sdio_fifo[(sdio_rptr + 2) & 511] << 8) | (uint32) sdio_fifo[(sdio_rptr + 3) & 511];
        sdio_rptr = (sdio_rptr + 4) & 511;
        return w;
    case 3:                                             /* FIFOB: the same for the second FIFO */
        w = ((uint32) sdio_fifob[sdio_rptrb & 511] << 24) | ((uint32) sdio_fifob[(sdio_rptrb + 1) & 511] << 16) |
            ((uint32) sdio_fifob[(sdio_rptrb + 2) & 511] << 8) | (uint32) sdio_fifob[(sdio_rptrb + 3) & 511];
        sdio_rptrb = (sdio_rptrb + 4) & 511;
        return w;
    case 10:                                            /* FIFOAS (BSWAP = 1): FIFOA with the four bytes reversed: the first byte of the card in bits 7:0 */
        w = sdio_read32 (2);
        return (w >> 24) | ((w >> 8) & 0xFF00) | ((w << 8) & 0xFF0000) | (w << 24);
    case 11:                                            /* FIFOBS (BSWAP = 1) */
        w = sdio_read32 (3);
        return (w >> 24) | ((w >> 8) & 0xFF00) | ((w << 8) & 0xFF0000) | (w << 24);
    case 4:
        return sdio_phy;
    default:
        return 0;
    }
}

static t_bool sdio_card_read (uint32 lba, uint8 *buf)
{
UNIT *uptr = &sdio_unit;
memset (buf, 0, 512);
if ((uptr->flags & UNIT_ATT) == 0)
    return FALSE;
if (sim_fseek (uptr->fileref, (t_addr) lba * 512, SEEK_SET))
    return FALSE;
sim_fread (buf, 1, 512, uptr->fileref);                 /* a short read leaves zeros */
return TRUE;
}

static t_bool sdio_card_write (uint32 lba, const uint8 *buf)
{
UNIT *uptr = &sdio_unit;
if ((uptr->flags & UNIT_ATT) == 0 || (uptr->flags & UNIT_RO))
    return FALSE;
if (sim_fseek (uptr->fileref, (t_addr) lba * 512, SEEK_SET))
    return FALSE;
if (sim_fwrite (buf, 1, 512, uptr->fileref) != 512)
    return FALSE;
fflush (uptr->fileref);
return TRUE;
}

static void sdio_start (uint32 cmdw)
{
uint32 idx = cmdw & 077;
sdio_lastcmd = idx;
sdio_ncmd++;
sdio_cur = idx;
sdio_cur_w = cmdw;
sdio_cur_fail = FALSE;
sdio_cmdfail = FALSE;
sdio_cmdok = 0;
sdio_cmdto = 0;
sdio_cur_xf = FALSE;
sdio_cur_lba = sdio_arg;
sdio_state = CS_CMD;
sdio_cardbusy = 0;
sdio_xferr = 0;
if (idx == 17 || idx == 18 || idx == 24) {             /* a data command: the injected failures */
    if (sdio_failskip > 0)
        sdio_failskip--;
    else if (sdio_failn > 0) {
        sdio_failn--;
        sdio_cur_fail = TRUE;
        }
    else if ((idx == 17 || idx == 18) && sdio_badcrc > 0) {
        sdio_badcrc--;
        sdio_cur_xf = TRUE;
        }
    }
if (idx == 13 && (sdio_arg >> 16) != sdio_rca)          /* a status request to another RCA: nobody answers */
    sdio_cur_fail = TRUE;
sim_activate (&sdio_unit, (idx == 17 || idx == 18) ? RD_DELAY : CMD_DELAY);
}

/* the end of the command phase */
static void sdio_done (void)
{
uint32 idx = sdio_cur;
uint32 rt = (sdio_cur_w & F_RTYPE) >> 8;
uint32 cid[4] = { 0xFE343253, 0x44000000, 0x20000002, 0x5201A5E7 };
int i;

if (sdio_cur_fail) {                                    /* no answer: the timeout error */
    sdio_err = 1;
    sdio_cmdto = 1;
    sdio_cmdfail = TRUE;
    sdio_state = CS_IDLE;
    sdio_cardbusy = 0;
    sdio_set_int ();
    sdio_prev55 = 0;
    return;
    }
switch (idx) {
    case 0:
        sdio_selected = 0;
        break;
    case 8:                                             /* echoes the argument */
        break;
    case 55:
        sdio_prev55 = 1;
        sdio_arg = 0x120;
        goto finish;
    case 41:
        if (sdio_prev55) {                              /* ACMD41 */
            sdio_acmd41_n++;
            sdio_arg = (sdio_acmd41_n >= sdio_ready_tries) ? 0xC0FF8000 : 0x40FF8000;
            sdio_err = 1;                               /* the R3 reply has no CRC: the controller latches the CRC error */
            sdio_prev55 = 0;
            goto finish;
            }
        break;
    case 2:                                             /* CID into FIFOA, big endian words */
        for (i = 0; i < 4; i++) {
            sdio_fifo[4 * i] = cid[i] >> 24; sdio_fifo[4 * i + 1] = cid[i] >> 16;
            sdio_fifo[4 * i + 2] = cid[i] >> 8; sdio_fifo[4 * i + 3] = cid[i];
            }
        sdio_rptr = 0;
        sdio_arg = 0;
        break;
    case 3:
        sdio_arg = (sdio_rca << 16) | 0x500;
        break;
    case 7:
        sdio_selected = ((sdio_arg >> 16) == sdio_rca);
        sdio_arg = 0x700;
        break;
    case 13:
        sdio_arg = 0x900;
        break;
    case 12:                                            /* stop transmission: the stream ends */
        sdio_mstream = FALSE;
        sdio_nstop++;
        sdio_arg = 0x900;
        break;
    case 18:                                            /* the first block of a stream goes to FIFOA; the next ones come with the MEM-only commands */
        sdio_mstream = TRUE;
        sdio_mlba = sdio_cur_lba + 1;
        sdio_nrd18++;
        /* fall through */
    case 17:
        if (!sdio_card_read (sdio_cur_lba, sdio_fifo)) {
            sdio_err = 1;
            sdio_state = CS_IDLE;
            sdio_set_int ();
            return;
            }
        sdio_nrd++;
        sdio_rptr = 0;
        sdio_arg = 0x900;
        if (sdio_cur_xf) {
            sdio_xferr = 1;
            sdio_err = 1;
            }
        break;
    case 24:
        sdio_arg = 0x900;
        sdio_cmdok = 1;
        sdio_cardbusy = 1;                              /* the card busy bit is set from the first sample after the command, as the board shows */
        sdio_state = CS_WRDATA;                         /* the data go out: the memory is busy */
        sim_activate (&sdio_unit, WR_DELAY);
        return;
    default:
        sdio_arg = 0x900;
        break;
    }
sdio_prev55 = 0;
finish:
(void) rt;
sdio_cmdok = 1;
sdio_state = CS_IDLE;
sdio_set_int ();
}

t_stat sdio_svc (UNIT *uptr)
{
switch (sdio_state) {
    case CS_CMD:
        sdio_done ();
        break;
    case CS_WRDATA:                                     /* the block is taken from the FIFO, the card is busy until it has written it */
        if (!sdio_card_write (sdio_cur_lba, sdio_fifo)) {
            sdio_err = 1;
            sdio_xferr = 1;
            sdio_state = CS_IDLE;
            sdio_set_int ();
            break;
            }
        sdio_nwr++;
        sdio_wptr = 0;
        sdio_rptr = 0;
        sdio_state = CS_WRBUSY;
        sdio_cardbusy = 1;
        sim_activate (&sdio_unit, WR_BUSY);
        break;
    case CS_MBLK:                                       /* the next block of the stream has arrived */
        if (sdio_cur_fail) {
            sdio_err = 1;
            sdio_cmdto = 1;
            sdio_cmdfail = TRUE;
            }
        else {
            uint8 *f = (sdio_cmdw & F_FIFOB) ? sdio_fifob : sdio_fifo;
            if (!sdio_card_read (sdio_mlba, f)) {
                sdio_err = 1;
                }
            else {
                if (f == sdio_fifob) sdio_rptrb = 0; else sdio_rptr = 0;
                sdio_nrd++;
                sdio_nmblk++;
                sdio_mlba++;
                if (sdio_cur_xf || (sdio_phy & PHY_SHDN) == 0) {        /* without shdn the clock runs on between the blocks: the data are lost */
                    sdio_xferr = 1;
                    sdio_err = 1;
                    }
                }
            }
        sdio_state = CS_IDLE;
        sdio_set_int ();
        break;
    case CS_WRBUSY:                                     /* released: the one interrupt of a write */
        sdio_cardbusy = 0;
        sdio_state = CS_IDLE;
        sdio_prev55 = 0;
        sdio_set_int ();
        break;
    default:
        break;
    }
return SCPE_OK;
}

static void sdio_write32 (int reg, uint32 v)
{
switch (reg) {
    case 0:                                             /* CMD */
        sdio_cmdw = v;
        if (v & F_ERR) {                                /* carries ERR: clears the latched error and runs */
            sdio_err = 0;
            sdio_xferr = 0;
            }
        else if (sdio_err)
            return;                                     /* refused while an error is latched */
        if (v & F_RST) {                                /* bit 7: the FIFO pointers */
            sdio_wptr = 0;
            sdio_rptr = 0;
            sdio_rptrb = 0;
            }
        if ((v & 0300) == F_CMDBIT && sdio_state == CS_IDLE)    /* bits 7:6 = 01: a command */
            sdio_start (v);
        else if ((v & 0300) == 0 && (v & F_MEM) && sdio_mstream && sdio_state == CS_IDLE) {     /* a MEM-only command: the next block of the stream */
            sdio_cur_w = v;
            sdio_cur_fail = FALSE;
            sdio_cur_xf = FALSE;
            sdio_cmdok = 0;
            sdio_cmdto = 0;
            if (sdio_failskip > 0)
                sdio_failskip--;
            else if (sdio_failn > 0) {
                sdio_failn--;
                sdio_cur_fail = TRUE;
                }
            else if (sdio_badcrc > 0) {
                sdio_badcrc--;
                sdio_cur_xf = TRUE;
                }
            sdio_state = CS_MBLK;
            sim_activate (&sdio_unit, RD_DELAY);
            }
        break;
    case 1:
        sdio_arg = v;
        break;
    case 2:                                             /* FIFOA: four bytes, the first one in the top byte */
        sdio_fifo[sdio_wptr & 511] = v >> 24;
        sdio_fifo[(sdio_wptr + 1) & 511] = v >> 16;
        sdio_fifo[(sdio_wptr + 2) & 511] = v >> 8;
        sdio_fifo[(sdio_wptr + 3) & 511] = v;
        sdio_wptr = (sdio_wptr + 4) & 511;
        break;
    case 10:                                            /* FIFOAS: the bytes reversed, then as FIFOA (whole words only: the byte selects are not modelled) */
        sdio_write32 (2, (v >> 24) | ((v >> 8) & 0xFF00) | ((v << 8) & 0xFF0000) | (v << 24));
        break;
    case 4:
        sdio_phy = v;
        break;
    default:
        break;
    }
}

t_stat sdio_rd (int32 *data, int32 PA, int32 access)
{
int reg = (PA >> 2) & 017;
if (reg == 15) {                                        /* the CSR, the low word; the high word reads 0 */
    if (PA & 2)
        *data = 0;
    else
        *data = (sdio_csr_int ? SDC_INT : 0) | (sdio_csr_ie ? SDC_IE : 0) | (sdio_err ? SDC_ERR : 0) | (sdio_csr_cp ? SDC_CP : 0);
    return SCPE_OK;
    }
if (reg >= 12 && reg <= 14)
    return sdio_cp_rd (reg, (PA & 2) != 0, data);
if ((PA & 2) == 0) {
    if (reg == 2 || reg == 3 || reg == 10 || reg == 11)
        sdio_cp_viol ();                                    /* the low half: the 32 bit read */
    sdio_rd32 = sdio_read32 (reg);
    *data = sdio_rd32 & 0177777;
    }
else
    *data = (sdio_rd32 >> 16) & 0177777;
return SCPE_OK;
}

t_stat sdio_wr (int32 data, int32 PA, int32 access)
{
int reg = (PA >> 2) & 017;
uint32 v;
if (reg == 15) {
    if ((PA & 2) == 0) {
        sdio_csr_ie = (data >> 6) & 1;
        if (data & SDC_INT)
            sdio_csr_int = 0;
        if (data & SDC_CP)
            sdio_csr_cp = 0;
        sdio_update_int ();
        }
    return SCPE_OK;
    }
if (reg >= 12 && reg <= 14) {
    sdio_cp_wr (reg, (PA & 2) != 0, data, access, PA);
    return SCPE_OK;
    }
if ((PA & 2) == 0) {                                    /* the low half: only latched */
    if (access == WRITEB) {
        uint32 mask = (PA & 1) ? 0177400 : 0377;
        sdio_wlo = (sdio_wlo & ~mask) | (data & mask);
        }
    else
        sdio_wlo = data & 0177777;
    sdio_wlo_valid = 1;
    }
else {
    v = (data & 0177777) << 16;
    v |= sdio_wlo_valid ? sdio_wlo : 0;
    if (!sdio_wlo_valid) {                              /* a lone high half changes only the upper 16 bits */
        uint32 cur = (reg == 1) ? sdio_arg : (reg == 4) ? sdio_phy : 0;
        v = (data << 16) | (cur & 0xFFFF);
        }
    sdio_wlo_valid = 0;
    if (reg == 0)
        sdio_cp_viol ();                                /* CMD write while a copy runs */
    sdio_write32 (reg, v);
    }
return SCPE_OK;
}

t_stat sdio_reset (DEVICE *dptr)
{
/* the RESET instruction (init_i of wb_sdio) clears only INT and IE; a command in flight, ERR and the card go on. The full reset is the power-up. */
sdio_csr_int = 0;
sdio_csr_ie = 0;
sdio_q = 0;
sdio_cp_init ();
CLR_INT (SDIO);
if (sdio_powered == 0) {
    sdio_powered = 1;
    sdio_err = 0;
    sdio_xferr = 0;
    sdio_cardbusy = 0;
    sdio_state = CS_IDLE;
    sdio_wlo_valid = 0;
    sdio_wptr = sdio_rptr = 0;
    sdio_prev55 = 0;
    sdio_acmd41_n = 0;
    sim_cancel (&sdio_unit);
    }
return SCPE_OK;
}

t_stat sdio_attach (UNIT *uptr, CONST char *cptr)
{
t_stat r = attach_unit (uptr, cptr);
return r;
}

t_stat sdio_detach (UNIT *uptr)
{
if (sdio_ncmd != 0 && getenv ("SDIO_STATS") != NULL)
    printf ("\r\nSDIO stats: cmds %u, blocks read %u, written %u, CMD18 %u, CMD12 %u, stream blocks after the first %u\r\n",
        sdio_ncmd, sdio_nrd, sdio_nwr, sdio_nrd18, sdio_nstop, sdio_nmblk);
if (sdio_ncp != 0 && getenv ("SDIO_STATS") != NULL)
    printf ("SDIO copy engine: copies %u, double words %u, ERR events %u\r\n", sdio_ncp, sdio_ncpw, sdio_ncperr);
return detach_unit (uptr);
}
