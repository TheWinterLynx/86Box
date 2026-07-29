/*
 * Intel 80386 TR6/TR7 TLB confidence-test model.
 *
 * The HP D2360 BIOS performs the architecturally documented 80386 TLB test as
 * part of its MPU confidence test.  Treating TR6 and TR7 as plain storage makes
 * that lookup test fail and produces "FATAL ERROR: MPU is not functioning
 * correctly".  This small diagnostic model implements the test-register
 * command protocol without coupling it to 86Box's runtime MMU/TLB internals.
 *
 * It is generic 80386 behaviour, not an HP-specific bypass: only explicit MOV
 * accesses to TR6/TR7 use this state, and normal address translation continues
 * through the existing 86Box MMU path.
 */
typedef struct {
    /* Page-aligned addresses and the three attributes compared by TR6. */
    uint32_t linear;
    uint32_t physical;
    uint8_t  valid;
    uint8_t  dirty;
    uint8_t  user;
    uint8_t  writable;
} i386tr_entry_t;

/* The 80386 diagnostic array exposes eight rows with four associative ways. */
static i386tr_entry_t i386tr_entries[8][4];

/*
 * Invalidate diagnostic entries when CR3 is loaded.  A real MOV CR3 flushes
 * the processor TLB, so retaining confidence-test entries across that event
 * would be architecturally inconsistent.
 */
static void
i386tr_invalidate(void)
{
    unsigned int row;
    unsigned int way;

    for (row = 0; row < 8; row++) {
        for (way = 0; way < 4; way++)
            i386tr_entries[row][way].valid = 0;
    }
}

/*
 * Decode one TR6 two-bit attribute command.  Intel encodes 01 as value zero
 * and 10 as value one; 00 and 11 are undefined and are not accepted as a hit.
 */
static uint8_t
i386tr_attribute_value(uint32_t command, unsigned int high_bit)
{
    const uint32_t pair = (command >> (high_bit - 1)) & 3;

    return (pair == 2);
}

/* Return whether a stored attribute satisfies its defined TR6 lookup pair. */
static int
i386tr_attribute_matches(uint32_t command, unsigned int high_bit, uint8_t value)
{
    const uint32_t pair = (command >> (high_bit - 1)) & 3;

    if (pair == 1)
        return value == 0;
    if (pair == 2)
        return value != 0;

    return 0;
}

/* Encode a matched entry's valid/dirty/user/write fields into returned TR6. */
static uint32_t
i386tr_encode_attributes(const i386tr_entry_t *entry)
{
    uint32_t value = entry->valid ? 0x00000800 : 0;

    value |= entry->dirty    ? 0x00000400 : 0x00000200;
    value |= entry->user     ? 0x00000100 : 0x00000080;
    value |= entry->writable ? 0x00000040 : 0x00000020;

    return value;
}

/*
 * Execute an 80386 TR6 command.
 *
 * command.bit0 = 0 writes a diagnostic entry selected by TR6.row and TR7.REP.
 * command.bit0 = 1 searches all four ways in that row.  A unique match returns
 * the physical page and sets TR7.HT; a miss or duplicate match clears HT.
 */
static void
i386tr_command(uint32_t command)
{
    const unsigned int row = (command >> 12) & 7;
    unsigned int       way;

    /* TR6 always retains the submitted command before result fields are added. */
    _tr[6] = command;

    if (!(command & 1)) {
        i386tr_entry_t *entry;

        /*
         * For a diagnostic write, TR7.HT arms the operation and TR7.REP
         * chooses one of the four associative ways.  An unarmed write is a
         * no-op, matching the documented confidence-test protocol.
         */
        if (!(_tr[7] & 0x10))
            return;

        way   = (_tr[7] >> 2) & 3;
        entry = &i386tr_entries[row][way];

        entry->linear   = command & 0xfffff000;
        entry->physical = _tr[7] & 0xfffff000;
        entry->valid    = (command >> 11) & 1;
        entry->dirty    = i386tr_attribute_value(command, 10);
        entry->user     = i386tr_attribute_value(command, 8);
        entry->writable = i386tr_attribute_value(command, 6);
        return;
    }

    {
        unsigned int hit_count = 0;
        unsigned int hit_way   = 0;

        /* Search the four ways in the selected row using TR6's compare fields. */
        for (way = 0; way < 4; way++) {
            const i386tr_entry_t *entry = &i386tr_entries[row][way];

            if ((entry->linear == (command & 0xfffff000)) &&
                (entry->valid == ((command >> 11) & 1)) &&
                i386tr_attribute_matches(command, 10, entry->dirty) &&
                i386tr_attribute_matches(command, 8, entry->user) &&
                i386tr_attribute_matches(command, 6, entry->writable)) {
                hit_count++;
                hit_way = way;
            }
        }

        if (hit_count == 1) {
            const i386tr_entry_t *entry = &i386tr_entries[row][hit_way];

            _tr[6] = (command & 0xfffff001) | i386tr_encode_attributes(entry);
            _tr[7] = entry->physical | 0x10 | (hit_way << 2);
        } else {
            /* Only the hit indication is architecturally useful on failure. */
            _tr[7] &= ~0x10U;
        }
    }
}


static int
opMOV_r_CRx_a16(uint32_t fetchdat)
{
    if ((CPL || (cpu_state.eflags & VM_FLAG)) && (cr0 & 1)) {
        x86gpf(NULL, 0);
        return 1;
    }
    fetch_ea_16(fetchdat);
    switch (cpu_reg) {
        case 0:
            cpu_state.regs[cpu_rm].l = cr0;
            if (cpu_flush_pending)
                cpu_state.regs[cpu_rm].l ^= 0x80000000;
            if (is486 || isibm486)
                cpu_state.regs[cpu_rm].l |= 0x10; /*ET hardwired on 486*/
            else {
                if (is386)
                    cpu_state.regs[cpu_rm].l |= 0x7fffffe0;
                else
                    cpu_state.regs[cpu_rm].l |= 0x7ffffff0;
            }
            break;
        case 2:
            cpu_state.regs[cpu_rm].l = cr2;
            break;
        case 3:
            cpu_state.regs[cpu_rm].l = cr3;
            break;
        case 4:
            if (cpu_has_feature(CPU_FEATURE_CR4)) {
                cpu_state.regs[cpu_rm].l = cr4;
                break;
            }
        default:
            cpu_state.pc = cpu_state.oldpc;
            x86illegal();
            break;
    }
    CLOCK_CYCLES(6);
    PREFETCH_RUN(6, 2, rmdat, 0, 0, 0, 0, 0);
    return 0;
}
static int
opMOV_r_CRx_a32(uint32_t fetchdat)
{
    if ((CPL || (cpu_state.eflags & VM_FLAG)) && (cr0 & 1)) {
        x86gpf(NULL, 0);
        return 1;
    }
    fetch_ea_32(fetchdat);
    switch (cpu_reg) {
        case 0:
            cpu_state.regs[cpu_rm].l = cr0;
            if (cpu_flush_pending)
                cpu_state.regs[cpu_rm].l ^= 0x80000000;
            if (is486 || isibm486)
                cpu_state.regs[cpu_rm].l |= 0x10; /*ET hardwired on 486*/
            else {
                if (is386)
                    cpu_state.regs[cpu_rm].l |= 0x7fffffe0;
                else
                    cpu_state.regs[cpu_rm].l |= 0x7ffffff0;
            }
            break;
        case 2:
            cpu_state.regs[cpu_rm].l = cr2;
            break;
        case 3:
            cpu_state.regs[cpu_rm].l = cr3;
            break;
        case 4:
            if (cpu_has_feature(CPU_FEATURE_CR4)) {
                cpu_state.regs[cpu_rm].l = cr4;
                break;
            }
        default:
            cpu_state.pc = cpu_state.oldpc;
            x86illegal();
            break;
    }
    CLOCK_CYCLES(6);
    PREFETCH_RUN(6, 2, rmdat, 0, 0, 0, 0, 1);
    return 0;
}

static int
opMOV_r_DRx_a16(uint32_t fetchdat)
{
    if ((CPL > 0) && (cr0 & 1)) {
        x86gpf(NULL, 0);
        return 1;
    }
#ifdef USE_DEBUG_REGS_486
    if ((dr[7] & 0x2000) && !(cpu_state.eflags & RF_FLAG)) {
        trap |= 16;
        return 1;
    }
#endif
    fetch_ea_16(fetchdat);
    switch (cpu_reg) {
        case 0 ... 3:
            cpu_state.regs[cpu_rm].l = dr[cpu_reg];
            break;
        case 4:
            if (cr4 & 0x8) {
                x86illegal();
                return 1;
            }
            fallthrough;
        case 6:
            cpu_state.regs[cpu_rm].l = dr[6];
            break;
        case 5:
            if (cr4 & 0x8) {
                x86illegal();
                return 1;
            }
            fallthrough;
        case 7:
            cpu_state.regs[cpu_rm].l = dr[7];
            break;
        default:
            x86illegal();
            return 1;
    }
    CLOCK_CYCLES(6);
    PREFETCH_RUN(6, 2, rmdat, 0, 0, 0, 0, 0);
    return 0;
}
static int
opMOV_r_DRx_a32(uint32_t fetchdat)
{
    if ((CPL > 0) && (cr0 & 1)) {
        x86gpf(NULL, 0);
        return 1;
    }
#ifdef USE_DEBUG_REGS_486
    if ((dr[7] & 0x2000) && !(cpu_state.eflags & RF_FLAG)) {
        trap |= 16;
        return 1;
    }
#endif
    fetch_ea_32(fetchdat);
    switch (cpu_reg) {
        case 0 ... 3:
            cpu_state.regs[cpu_rm].l = dr[cpu_reg];
            break;
        case 4:
            if (cr4 & 0x8) {
                x86illegal();
                return 1;
            }
            fallthrough;
        case 6:
            cpu_state.regs[cpu_rm].l = dr[6];
            break;
        case 5:
            if (cr4 & 0x8) {
                x86illegal();
                return 1;
            }
            fallthrough;
        case 7:
            cpu_state.regs[cpu_rm].l = dr[7];
            break;
        default:
            x86illegal();
            return 1;
    }
    CLOCK_CYCLES(6);
    PREFETCH_RUN(6, 2, rmdat, 0, 0, 0, 0, 1);
    return 0;
}

static int
opMOV_CRx_r_a16(uint32_t fetchdat)
{
    uint32_t old_cr0 = cr0;

    if ((CPL || (cpu_state.eflags & VM_FLAG)) && (cr0 & 1)) {
        x86gpf(NULL, 0);
        return 1;
    }
    fetch_ea_16(fetchdat);
    switch (cpu_reg) {
        case 0:
            if ((cpu_state.regs[cpu_rm].l ^ cr0) & 0x00000001)
                flushmmucache();
            else if ((cpu_state.regs[cpu_rm].l ^ cr0) & 0x80000000) {
                if (is_p6 || cpu_use_dynarec)
                    flushmmucache();
                else {
                    flushmmucache_nopc();
                    cpu_flush_pending = 1;
                }
            } else if ((cpu_state.regs[cpu_rm].l ^ cr0) & WP_FLAG)
                flushmmucache_write();
            /* Make sure CPL = 0 when switching from real mode to protected mode. */
            if ((cpu_state.regs[cpu_rm].l & 0x01) && !(cr0 & 0x01))
                cpu_state.seg_cs.access &= 0x9f;
            cr0 = cpu_state.regs[cpu_rm].l;
            if (cpu_16bitbus)
                cr0 |= 0x10;
            if (hascache && !(cr0 & (1 << 30)))
                cpu_cache_int_enabled = 1;
            else
                cpu_cache_int_enabled = 0;
            if (hascache && ((cr0 ^ old_cr0) & (1 << 30)))
                cpu_update_waitstates();
            if (cr0 & 1)
                cpu_cur_status |= CPU_STATUS_PMODE;
            else
                cpu_cur_status &= ~CPU_STATUS_PMODE;
            break;
        case 2:
            cr2 = cpu_state.regs[cpu_rm].l;
            break;
        case 3:
            cr3 = cpu_state.regs[cpu_rm].l;
            /* MOV CR3 flushes both the real and diagnostic 80386 TLB state. */
            i386tr_invalidate();
            flushmmucache();
            break;
        case 4:
            if (cpu_has_feature(CPU_FEATURE_CR4)) {
                if (((cpu_state.regs[cpu_rm].l ^ cr4) & cpu_CR4_mask) & (CR4_PSE | CR4_PAE | CR4_PGE))
                    flushmmucache();
                cr4 = cpu_state.regs[cpu_rm].l & cpu_CR4_mask;
                break;
            }

        default:
            cpu_state.pc = cpu_state.oldpc;
            x86illegal();
            break;
    }
    CLOCK_CYCLES(10);
    PREFETCH_RUN(10, 2, rmdat, 0, 0, 0, 0, 0);
    return 0;
}
static int
opMOV_CRx_r_a32(uint32_t fetchdat)
{
    uint32_t old_cr0 = cr0;

    if ((CPL || (cpu_state.eflags & VM_FLAG)) && (cr0 & 1)) {
        x86gpf(NULL, 0);
        return 1;
    }
    fetch_ea_32(fetchdat);
    switch (cpu_reg) {
        case 0:
            if ((cpu_state.regs[cpu_rm].l ^ cr0) & 0x00000001)
                flushmmucache();
            else if ((cpu_state.regs[cpu_rm].l ^ cr0) & 0x80000000) {
                if (is_p6 || cpu_use_dynarec)
                    flushmmucache();
                else {
                    flushmmucache_nopc();
                    cpu_flush_pending = 1;
                }
            } else if ((cpu_state.regs[cpu_rm].l ^ cr0) & WP_FLAG)
                flushmmucache_write();
            /* Make sure CPL = 0 when switching from real mode to protected mode. */
            if ((cpu_state.regs[cpu_rm].l & 0x01) && !(cr0 & 0x01))
                cpu_state.seg_cs.access &= 0x9f;
            cr0 = cpu_state.regs[cpu_rm].l;
            if (cpu_16bitbus)
                cr0 |= 0x10;
            if (hascache && !(cr0 & (1 << 30)))
                cpu_cache_int_enabled = 1;
            else
                cpu_cache_int_enabled = 0;
            if (hascache && ((cr0 ^ old_cr0) & (1 << 30)))
                cpu_update_waitstates();
            if (cr0 & 1)
                cpu_cur_status |= CPU_STATUS_PMODE;
            else
                cpu_cur_status &= ~CPU_STATUS_PMODE;
            break;
        case 2:
            cr2 = cpu_state.regs[cpu_rm].l;
            break;
        case 3:
            cr3 = cpu_state.regs[cpu_rm].l;
            /* MOV CR3 flushes both the real and diagnostic 80386 TLB state. */
            i386tr_invalidate();
            flushmmucache();
            break;
        case 4:
            if (cpu_has_feature(CPU_FEATURE_CR4)) {
                if (((cpu_state.regs[cpu_rm].l ^ cr4) & cpu_CR4_mask) & (CR4_PSE | CR4_PAE | CR4_PGE))
                    flushmmucache();
                cr4 = cpu_state.regs[cpu_rm].l & cpu_CR4_mask;
                break;
            }

        default:
            cpu_state.pc = cpu_state.oldpc;
            x86illegal();
            break;
    }
    CLOCK_CYCLES(10);
    PREFETCH_RUN(10, 2, rmdat, 0, 0, 0, 0, 1);
    return 0;
}

static int
opMOV_DRx_r_a16(uint32_t fetchdat)
{
    if ((CPL > 0) && (cr0 & 1)) {
        x86gpf(NULL, 0);
        return 1;
    }
#ifdef USE_DEBUG_REGS_486
    if ((dr[7] & 0x2000) && !(cpu_state.eflags & RF_FLAG)) {
        trap |= 16;
        x86gen();
        return 1;
    }
#endif
    fetch_ea_16(fetchdat);
    switch (cpu_reg) {
        case 0 ... 3:
            dr[cpu_reg] = cpu_state.regs[cpu_rm].l;
            break;
        case 4:
            if (cr4 & 0x8) {
                x86illegal();
                return 1;
            }
            fallthrough;
        case 6:
            dr[6] = (dr[6] & 0xffff0ff0) | (cpu_state.regs[cpu_rm].l & 0x0000f00f);
            break;
        case 5:
            if (cr4 & 0x8) {
                x86illegal();
                return 1;
            }
            fallthrough;
        case 7:
            dr[7] = cpu_state.regs[cpu_rm].l | 0x00000400;
            break;
        default:
            x86illegal();
            return 1;
    }
    CLOCK_CYCLES(6);
    PREFETCH_RUN(6, 2, rmdat, 0, 0, 0, 0, 0);
#ifdef USE_DEBUG_REGS_486
    CPU_BLOCK_END();
#endif
    return 0;
}
static int
opMOV_DRx_r_a32(uint32_t fetchdat)
{
    if ((CPL > 0) && (cr0 & 1)) {
        x86gpf(NULL, 0);
        return 1;
    }
#ifdef USE_DEBUG_REGS_486
    if ((dr[7] & 0x2000) && !(cpu_state.eflags & RF_FLAG)) {
        trap |= 16;
        return 1;
    }
#endif
    fetch_ea_16(fetchdat);
    switch (cpu_reg) {
        case 0 ... 3:
            dr[cpu_reg] = cpu_state.regs[cpu_rm].l;
            break;
        case 4:
            if (cr4 & 0x8) {
                x86illegal();
                return 1;
            }
            fallthrough;
        case 6:
            dr[6] = (dr[6] & 0xffff0ff0) | (cpu_state.regs[cpu_rm].l & 0x0000f00f);
            break;
        case 5:
            if (cr4 & 0x8) {
                x86illegal();
                return 1;
            }
            fallthrough;
        case 7:
            dr[7] = cpu_state.regs[cpu_rm].l | 0x00000400;
            break;
        default:
            x86illegal();
            return 1;
    }
    CLOCK_CYCLES(6);
    PREFETCH_RUN(6, 2, rmdat, 0, 0, 0, 0, 1);
#ifdef USE_DEBUG_REGS_486
    CPU_BLOCK_END();
#endif
    return 0;
}

static void
opMOV_r_TRx(void)
{
#if 0
    uint32_t base;

    base = _tr[4] & 0xfffff800;
#endif

    switch (cpu_reg) {
        case 3:
#if 0
            pclog("[R] %08X cache = %08X\n", base + cache_index, _tr[3]);
#endif
            _tr[3]      = *(uint32_t *) &(_cache[cache_index]);
            cache_index = (cache_index + 4) & 0xf;
            break;
    }
    cpu_state.regs[cpu_rm].l = _tr[cpu_reg];
    CLOCK_CYCLES(6);
}
static int
opMOV_r_TRx_a16(uint32_t fetchdat)
{
    if ((cpu_s->cpu_type == CPU_PENTIUM) || ((CPL || (cpu_state.eflags & VM_FLAG)) && (cr0 & 1))) {
        x86gpf(NULL, 0);
        return 1;
    }
    fetch_ea_16(fetchdat);
    opMOV_r_TRx();
    PREFETCH_RUN(6, 2, rmdat, 0, 0, 0, 0, 0);
    return 0;
}
static int
opMOV_r_TRx_a32(uint32_t fetchdat)
{
    if ((cpu_s->cpu_type == CPU_PENTIUM) || ((CPL || (cpu_state.eflags & VM_FLAG)) && (cr0 & 1))) {
        x86gpf(NULL, 0);
        return 1;
    }
    fetch_ea_32(fetchdat);
    opMOV_r_TRx();
    PREFETCH_RUN(6, 2, rmdat, 0, 0, 0, 0, 1);
    return 0;
}

static void
opMOV_TRx_r(void)
{
    uint32_t base;
    int      i;
    int      ctl;

    /* On an 80386, a TR6 write executes the TLB-test command protocol. */
    if (is386 && (cpu_reg == 6))
        i386tr_command(cpu_state.regs[cpu_rm].l);
    else
        _tr[cpu_reg] = cpu_state.regs[cpu_rm].l;

    base         = _tr[4] & 0xfffff800;
    ctl          = _tr[5] & 3;
    switch (cpu_reg) {
        case 3:
#if 0
            pclog("[W] %08X cache = %08X\n", base + cache_index, _tr[3]);
#endif
            *(uint32_t *) &(_cache[cache_index]) = _tr[3];
            cache_index                          = (cache_index + 4) & 0xf;
            break;
        case 4:
#if 0
            if (!(cr0 & 1) && !(_tr[5] & (1 << 19)))
                pclog("TAG = %08X, DEST = %08X\n", base, base + cache_index - 16);
#endif
            break;
        case 5:
#if 0
            pclog("[16] EXT = %i (%i), SET = %04X\n", !!(_tr[5] & (1 << 19)), _tr[5] & 0x03, _tr[5] & 0x7f0);
#endif
            if (!(_tr[5] & (1 << 19))) {
                switch (ctl) {
                    case 0:
#if 0
                        pclog("    Cache fill or read...\n", base);
#endif
                        break;
                    case 1:
                        base += (_tr[5] & 0x7f0);
#if 0
                        pclog("    Writing 16 bytes to   %08X...\n", base);
#endif
                        for (i = 0; i < 16; i += 4)
                            mem_writel_phys(base + i, *(uint32_t *) &(_cache[i]));
                        break;
                    case 2:
                        base += (_tr[5] & 0x7f0);
#if 0
                        pclog("    Reading 16 bytes from %08X...\n", base);
#endif
                        for (i = 0; i < 16; i += 4)
                            *(uint32_t *) &(_cache[i]) = mem_readl_phys(base + i);
                        break;
                    case 3:
#if 0
                        pclog("    Cache invalidate/flush...\n", base);
#endif
                        break;
                }
            }
            break;
    }
    CLOCK_CYCLES(6);
}
static int
opMOV_TRx_r_a16(uint32_t fetchdat)
{
    if ((cpu_s->cpu_type == CPU_PENTIUM) || ((CPL || (cpu_state.eflags & VM_FLAG)) && (cr0 & 1))) {
        x86gpf(NULL, 0);
        return 1;
    }
    fetch_ea_16(fetchdat);
    opMOV_TRx_r();
    PREFETCH_RUN(6, 2, rmdat, 0, 0, 0, 0, 0);
    return 0;
}
static int
opMOV_TRx_r_a32(uint32_t fetchdat)
{
    if ((cpu_s->cpu_type == CPU_PENTIUM) || ((CPL || (cpu_state.eflags & VM_FLAG)) && (cr0 & 1))) {
        x86gpf(NULL, 0);
        return 1;
    }
    fetch_ea_32(fetchdat);
    opMOV_TRx_r();
    PREFETCH_RUN(6, 2, rmdat, 0, 0, 0, 0, 1);
    return 0;
}
