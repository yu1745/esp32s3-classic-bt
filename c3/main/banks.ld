MEMORY {
    dump_a (rw) : ORIGIN = 0x3fca0000, LENGTH = 128K
    stage_b (rw) : ORIGIN = 0x3fcc0000, LENGTH = 64K
}
iq_a = ORIGIN(dump_a);
ASSERT(_iram_end <= 0x403a0000, "capture overlaps IRAM")
ASSERT(_heap_start <= iq_a && _bss_end <= iq_a && _data_end <= iq_a, "capture overlaps DRAM")
tx_stage = ORIGIN(stage_b);
