/*
 * DipStick for NanoVNA-F V2: screenshots, saved as SHOT001.PNG, SHOT002.PNG ... on the update drive (the
 * 16 MB flash chip that shows as a USB drive when the unit is switched on holding the middle button: the
 * drive callsign.txt is read from).
 *
 * The picture is the screen as last drawn: its display list (dt_gfx.c) drawn again, four lines at a time,
 * into a PNG: 8-bit RGB, no line filters, one deflate block with the fixed Huffman codes. A run of the same
 * pixel copies the pixel before it, a stretch the same as the line above copies that line. DipStick's
 * screens are mostly flat colour, so one comes to 60 to 90 KB: a second or two to save.
 *
 * The drive is FAT12 or FAT16 (as callsign.c finds it). So that nothing can leave it broken (the drive
 * full, the power cut), the file goes on in this order: its data into free clusters (in order, skipping
 * any in use), then its chain in the first FAT and the others, then its folder entry. Nothing points at
 * the new clusters before that last step, and if anything fails before the FAT, the drive is as it was.
 *
 * The chip erases 4 KB at a time (to FF) and programs 256-byte pages (bits 1 to 0 only), so all writing
 * goes through one 4 KB block in RAM: read first (unless every byte of it is in free clusters), changed,
 * then erased and programmed back.
 *
 * #included after dt_ui.c (which calls shot_take) by dipstick.c and by the simulator, which define:
 *   shot_hw_read(addr, buf, len); shot_hw_erase(addr): 4 KB, 1 = done; shot_hw_program(addr, buf, len):
 *   inside one 256-byte page, 1 = done; shot_hw_protected(): 1 = the chip is write-protected;
 *   shot_hw_busy(percent): show progress (-1: finished);
 *   SHOT_BAND (uint16_t *), SHOT_BAND_PX: lines to draw into; SHOT_MEM (uint8_t *), SHOT_MEM_SIZE: the rest.
 * GPL v3 or later, like DipStick.
 */
#define SHOT_IDAT    4096u                         /* PNG data kept until a chunk of it is written */
#define SHOT_NONE    0xFFFFFFFFu
#define SHOT_SECTORS 32768u                        /* the drive: 16 MB in 512-byte sectors */
#define SHOT_LINES   4                             /* lines drawn at a time */
_Static_assert(SHOT_MEM_SIZE >= 4096 + 2 * DT_DW + SHOT_IDAT + 64, "room for a flash block, a line, PNG data and the FAT cache");
_Static_assert(SHOT_BAND_PX >= SHOT_LINES * DT_DW, "room to draw four lines");

typedef struct {
  uint32_t fat, fatlen, root, nroot, data, nclus, cbytes;   /* byte addresses (fat, root, data) and sizes */
  uint8_t nfat, fat16;
} shot_fs_t;
static shot_fs_t sfs;
static uint8_t *sb_blk, *pz_idat, *sf_line;       /* the 4 KB block, PNG data waiting, the FAT cache (64 bytes) */
static uint16_t *sp_prev;                         /* the line drawn before (bytes swapped, as drawn) */
static uint32_t sb_addr, sf_line_at;              /* which block and which piece of the FAT they hold */
static uint8_t sb_dirty, sw_err;
static uint32_t sw_c0, sw_c, sw_off, sw_n, sw_size;   /* the file: first and current cluster, bytes in it, clusters, size */
static uint32_t pz_bits, pz_n, pz_a, pz_b;        /* deflate's bits waiting, PNG data waiting, Adler-32 */
static uint8_t pz_nbits;
static uint16_t sp_rows;

static uint32_t sh_u16(const uint8_t *p) { return p[0] | (uint32_t)p[1] << 8; }
static uint32_t sh_u32(const uint8_t *p) { return sh_u16(p) | sh_u16(p + 2) << 16; }
static void sh_be32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v; }

/* ---- the drive ---- */
static int shot_is_fat(const uint8_t *s) {         /* as callsign.c: a FAT12 or FAT16 volume starts here */
  return s[510] == 0x55 && s[511] == 0xAA && (s[0] == 0xEB || s[0] == 0xE9) && sh_u16(s + 11) == 512 &&
         s[13] && sh_u16(s + 14) && s[16] >= 1 && s[16] <= 2 && sh_u16(s + 17) && sh_u16(s + 22);
}
static int shot_mount(uint8_t *s) {
  uint32_t vol = 0;
  shot_hw_read(0, s, 512);
  if (!shot_is_fat(s)) {                           /* a partition table? then the first partition */
    if (s[510] != 0x55 || s[511] != 0xAA) return 0;
    vol = sh_u32(s + 0x1BE + 8);
    if (!vol || vol >= SHOT_SECTORS) return 0;
    shot_hw_read(vol * 512u, s, 512);
    if (!shot_is_fat(s)) return 0;
  }
  uint32_t spc = s[13], spf = sh_u16(s + 22), tot = sh_u16(s + 19) ? sh_u16(s + 19) : sh_u32(s + 32);
  uint32_t fat = vol + sh_u16(s + 14), root = fat + s[16] * spf, nroot = sh_u16(s + 17);
  uint32_t data = root + (nroot * 32 + 511) / 512, end = vol + tot;
  if ((spc & (spc - 1)) || end > SHOT_SECTORS || data >= end) return 0;
  uint32_t nclus = (end - data) / spc;
  if (!nclus || nclus >= 65525) return 0;          /* (FAT32 has no fixed root folder: not ours to write) */
  sfs.fat16 = nclus >= 4085;
  if ((sfs.fat16 ? (nclus + 2) * 2 : ((nclus + 2) * 3 + 1) / 2) > spf * 512) return 0;   /* every cluster in the FAT */
  sfs.fat = fat * 512; sfs.fatlen = spf * 512; sfs.nfat = s[16];
  sfs.root = root * 512; sfs.nroot = nroot; sfs.data = data * 512;
  sfs.nclus = nclus; sfs.cbytes = spc * 512;
  return 1;
}
/* Cluster c's entry in the first FAT (0: free) */
static uint32_t shot_fat_get(uint32_t c) {
  uint32_t off = sfs.fat + (sfs.fat16 ? c * 2 : c + c / 2);
  if (sf_line_at == SHOT_NONE || off < sf_line_at || off + 1 >= sf_line_at + 64) {
    sf_line_at = off & ~31u;
    shot_hw_read(sf_line_at, sf_line, 64);
  }
  uint32_t v = sf_line[off - sf_line_at] | (uint32_t)sf_line[off - sf_line_at + 1] << 8;
  return sfs.fat16 ? v : (c & 1) ? v >> 4 : v & 0xFFF;
}
static uint32_t shot_next_free(uint32_t c) {       /* the first free cluster from c on (0: none) */
  for (; c < sfs.nclus + 2; c++) if (!shot_fat_get(c)) return c;
  return 0;
}
/* The next SHOTnnn.PNG number, and a folder slot for it (deleted or never used) */
static int shot_scan(uint8_t *s, uint32_t *slot, int *num) {
  uint32_t free_slot = SHOT_NONE;
  int top = 0;
  for (uint32_t i = 0; i < sfs.nroot; i++) {
    if (!(i % 16)) shot_hw_read(sfs.root + i * 32, s, 512);
    const uint8_t *e = s + (i % 16) * 32;
    if (e[0] == 0) { if (free_slot == SHOT_NONE) free_slot = i; break; }   /* the end of the folder */
    if (e[0] == 0xE5) { if (free_slot == SHOT_NONE) free_slot = i; continue; }
    if ((e[11] & 0x0F) == 0x0F) continue;          /* part of a long name */
    if (!memcmp(e, "SHOT", 4) && !memcmp(e + 7, " PNG", 4) &&
        e[4] >= '0' && e[4] <= '9' && e[5] >= '0' && e[5] <= '9' && e[6] >= '0' && e[6] <= '9') {
      int n = (e[4] - '0') * 100 + (e[5] - '0') * 10 + (e[6] - '0');
      if (n > top) top = n;
    }
  }
  if (free_slot == SHOT_NONE || top >= 999) return SHOT_NONAME;
  *slot = free_slot; *num = top + 1;
  return SHOT_OK;
}

/* ---- writing, one 4 KB block at a time ---- */
static int sb_flush(void) {
  if (sb_addr == SHOT_NONE || !sb_dirty) return 1;
  sb_dirty = 0;
  if (!shot_hw_erase(sb_addr)) return 0;
  for (uint32_t p = 0; p < 4096; p += 256) {
    uint32_t i = 0;
    while (i < 256 && sb_blk[p + i] == 0xFF) i++;
    if (i < 256 && !shot_hw_program(sb_addr + p, sb_blk + p, 256)) return 0;   /* (a page all FF stays erased) */
  }
  return 1;
}
/* Every byte of the block at a is in free clusters (ours count: the FAT shows them free until the end) */
static int sb_free(uint32_t a) {
  if (a < sfs.data || a + 4096 > sfs.data + sfs.nclus * sfs.cbytes) return 0;
  for (uint32_t c = (a - sfs.data) / sfs.cbytes + 2; sfs.data + (c - 2) * sfs.cbytes < a + 4096; c++)
    if (shot_fat_get(c)) return 0;
  return 1;
}
static int sb_get(uint32_t addr) {                 /* the block holding addr, in RAM */
  uint32_t a = addr & ~4095u;
  if (a == sb_addr) return 1;
  if (!sb_flush()) return 0;
  sb_addr = a;
  if (sb_free(a)) memset(sb_blk, 0xFF, 4096);
  else shot_hw_read(a, sb_blk, 4096);
  return 1;
}
static void sb_set(uint32_t addr, uint8_t v, uint8_t mask) {   /* the bits of mask at addr, to v's */
  if (sw_err) return;
  if (!sb_get(addr)) { sw_err = SHOT_WRITE; return; }
  uint8_t *p = sb_blk + (addr & 4095);
  *p = (uint8_t)((*p & ~mask) | (v & mask));
  sb_dirty = 1;
}
/* On the end of the file, taking free clusters in order */
static void shot_out(const uint8_t *p, uint32_t n) {
  while (n && !sw_err) {
    if (!sw_c || sw_off == sfs.cbytes) {
      uint32_t c = shot_next_free(sw_c ? sw_c + 1 : 2);
      if (!c) { sw_err = SHOT_FULL; return; }
      if (!sw_c) sw_c0 = c;
      sw_c = c; sw_off = 0; sw_n++;
    }
    uint32_t addr = sfs.data + (sw_c - 2) * sfs.cbytes + sw_off;
    if (!sb_get(addr)) { sw_err = SHOT_WRITE; return; }
    uint32_t k = 4096 - (addr & 4095);
    if (k > sfs.cbytes - sw_off) k = sfs.cbytes - sw_off;
    if (k > n) k = n;
    memcpy(sb_blk + (addr & 4095), p, k);
    sb_dirty = 1;
    p += k; n -= k; sw_off += k; sw_size += k;
  }
}
static void shot_fat_set(uint32_t base, uint32_t c, uint32_t v) {   /* cluster c's entry in the FAT at base */
  if (sfs.fat16) { sb_set(base + 2 * c, (uint8_t)v, 0xFF); sb_set(base + 2 * c + 1, (uint8_t)(v >> 8), 0xFF); return; }
  uint32_t o = base + c + c / 2;                   /* FAT12: three nibbles, sharing a byte with the neighbour */
  if (c & 1) { sb_set(o, (uint8_t)(v << 4), 0xF0); sb_set(o + 1, (uint8_t)(v >> 4), 0xFF); }
  else { sb_set(o, (uint8_t)v, 0xFF); sb_set(o + 1, (uint8_t)(v >> 8), 0x0F); }
}

/* ---- PNG ---- */
static uint32_t sh_crc(uint32_t c, const uint8_t *p, uint32_t n) {   /* CRC-32, a nibble at a time */
  static const uint32_t t[16] = {0x00000000, 0x1DB71064, 0x3B6E20C8, 0x26D930AC, 0x76DC4190, 0x6B6B51F4, 0x4DB26158, 0x5005713C,
                                 0xEDB88320, 0xF00F9344, 0xD6D6A3E8, 0xCB61B38C, 0x9B64C2B0, 0x86D3D2D4, 0xA00AE278, 0xBDBDF21C};
  while (n--) { c ^= *p++; c = (c >> 4) ^ t[c & 15]; c = (c >> 4) ^ t[c & 15]; }
  return c;
}
static void shot_chunk(const char *type, const uint8_t *d, uint32_t n) {
  uint8_t h[8];
  sh_be32(h, n); memcpy(h + 4, type, 4);
  shot_out(h, 8); shot_out(d, n);
  sh_be32(h, sh_crc(sh_crc(0xFFFFFFFFu, (const uint8_t *)type, 4), d, n) ^ 0xFFFFFFFFu);
  shot_out(h, 4);
}
static void pz_byte(uint8_t b) {
  pz_idat[pz_n++] = b;
  if (pz_n == SHOT_IDAT) { shot_chunk("IDAT", pz_idat, pz_n); pz_n = 0; }
}
static void pz_put(uint32_t v, int n) {            /* n bits of v, lowest first */
  pz_bits |= v << pz_nbits; pz_nbits = (uint8_t)(pz_nbits + n);
  while (pz_nbits >= 8) { pz_byte((uint8_t)pz_bits); pz_bits >>= 8; pz_nbits = (uint8_t)(pz_nbits - 8); }
}
static void pz_huff(uint32_t code, int n) {        /* a Huffman code goes in from its top bit */
  uint32_t r = 0;
  for (int i = 0; i < n; i++) { r = (r << 1) | (code & 1); code >>= 1; }
  pz_put(r, n);
}
static void pz_lit(uint8_t b) { if (b < 144) pz_huff(0x30u + b, 8); else pz_huff(0x190u + b - 144, 9); }
static void pz_copy(int len, uint32_t dist) {      /* len (3 to 258) bytes again, from dist back */
  static const uint16_t lb[29] = {3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
  static const uint8_t le[29] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
  static const uint16_t db[30] = {1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537,
                                  2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577};
  int i = 28, k = 29;
  while (lb[i] > len) i--;
  if (i < 23) pz_huff((uint32_t)(i + 1), 7);      /* length codes 257 to 279: 7 bits */
  else pz_huff(0xC0u + (uint32_t)(i - 23), 8);     /* 280 to 285: 8 bits */
  if (le[i]) pz_put((uint32_t)(len - lb[i]), le[i]);
  while (db[k] > dist) k--;
  pz_huff((uint32_t)k, 5);
  if (k >= 4) pz_put(dist - db[k], (k >> 1) - 1);
}
static void pz_rgb(uint16_t v, uint8_t *o) {       /* a drawn pixel (RGB565, bytes swapped) as 8-bit R, G, B */
  uint16_t c = (uint16_t)((v >> 8) | (v << 8));
  uint8_t r = (uint8_t)(c >> 11), g = (uint8_t)((c >> 5) & 63), b = (uint8_t)(c & 31);
  o[0] = (uint8_t)(r << 3 | r >> 2); o[1] = (uint8_t)(g << 2 | g >> 4); o[2] = (uint8_t)(b << 3 | b >> 2);
}
static void pz_line(const uint16_t *cur, const uint16_t *up) {
  uint32_t a = pz_a, b = pz_b;
  pz_lit(0); b += a;                               /* the line's filter: none */
  for (int x = 0; x < DT_DW;) {
    int nu = 0, nr = 0;
    if (up) while (x + nu < DT_DW && cur[x + nu] == up[x + nu]) nu++;
    if (x) while (x + nr < DT_DW && cur[x + nr] == cur[x - 1]) nr++;
    int n = nu > nr ? nu : nr;
    uint8_t px[3];
    if (n) {                                       /* copied: from the line above, or the pixel before */
      uint32_t d = nu > nr ? 3u * DT_DW + 1 : 3;
      for (int len = 3 * n; len;) { int k = len > 258 ? 258 : len; pz_copy(k, d); len -= k; }   /* (258 is 86 pixels) */
    } else {
      pz_rgb(cur[x], px); pz_lit(px[0]); pz_lit(px[1]); pz_lit(px[2]);
      n = 1;
    }
    for (int i = 0; i < n; i++, x++) { pz_rgb(cur[x], px); a += px[0]; b += a; a += px[1]; b += a; a += px[2]; b += a; }
  }
  pz_a = a % 65521; pz_b = b % 65521;
}
static void shot_flush(int y, int h, const uint16_t *buf) {   /* dt_gfx_render's lines, into the PNG */
  (void)y;
  for (int r = 0; r < h; r++, sp_rows++) {
    const uint16_t *cur = buf + r * DT_DW;
    pz_line(cur, !sp_rows ? NULL : r ? cur - DT_DW : sp_prev);
  }
  memcpy(sp_prev, buf + (h - 1) * DT_DW, 2 * DT_DW);
  shot_hw_busy(sp_rows * 100 / DT_DH);
}
static uint16_t sh_dos_date(void) {                /* the firmware's build date (the unit has no clock) */
  static const char m[] = "JanFebMarAprMayJunJulAugSepOctNovDec";
  const char *s = __DATE__;                        /* "Dec 13 2026" */
  int mon = 1;
  for (int i = 0; i < 12; i++) if (!memcmp(s, m + 3 * i, 3)) mon = i + 1;
  int day = (s[4] == ' ' ? 0 : s[4] - '0') * 10 + (s[5] - '0');
  int year = (s[7] - '0') * 1000 + (s[8] - '0') * 100 + (s[9] - '0') * 10 + (s[10] - '0');
  return (uint16_t)((year - 1980) << 9 | mon << 5 | day);
}

/* Saves the screen as last drawn. name: "SHOT001.PNG" (13 bytes) when it's saved. Returns a SHOT_ answer. */
static int shot_take(char *name) {
  uint8_t *m = SHOT_MEM;
  sb_blk = m; sp_prev = (uint16_t *)(void *)(m + 4096); pz_idat = m + 4096 + 2 * DT_DW; sf_line = pz_idat + SHOT_IDAT;
  sb_addr = sf_line_at = SHOT_NONE; sb_dirty = 0; sw_err = 0;
  sw_c0 = sw_c = sw_off = sw_n = sw_size = 0;
  if (!shot_mount(sb_blk)) return SHOT_NODRIVE;
  uint32_t slot;
  int num, r = shot_scan(sb_blk, &slot, &num);
  if (r) return r;
  if (shot_hw_protected()) return SHOT_WRITE;
  shot_hw_busy(0);
  // The file's data: signature, header, the picture, the end
  static const uint8_t sig[8] = {0x89, 'P', 'N', 'G', 13, 10, 26, 10};
  uint8_t h[32];
  shot_out(sig, 8);
  sh_be32(h, DT_DW); sh_be32(h + 4, DT_DH); h[8] = 8; h[9] = 2; h[10] = h[11] = h[12] = 0;   /* 8-bit RGB */
  shot_chunk("IHDR", h, 13);
  pz_n = pz_bits = 0; pz_nbits = 0; pz_a = 1; pz_b = 0; sp_rows = 0;
  pz_byte(0x78); pz_byte(0x01);                    /* zlib: deflate, 32 KB window */
  pz_put(3, 3);                                    /* the only block: last (1), fixed codes (01) */
  dt_gfx_render(0, DT_H, SHOT_BAND, SHOT_LINES * DT_DW, shot_flush);
  pz_huff(0, 7);                                   /* the end of the block */
  if (pz_nbits) pz_put(0, 8 - pz_nbits);
  pz_byte((uint8_t)(pz_b >> 8)); pz_byte((uint8_t)pz_b); pz_byte((uint8_t)(pz_a >> 8)); pz_byte((uint8_t)pz_a);
  if (pz_n) shot_chunk("IDAT", pz_idat, pz_n);
  shot_chunk("IEND", pz_idat, 0);
  if (sp_rows != DT_DH && !sw_err) sw_err = SHOT_WRITE;   /* nothing was drawn */
  if (!sw_err && !sb_flush()) sw_err = SHOT_WRITE;
  if (sw_err) { shot_hw_busy(-1); return sw_err; }      /* nothing points at what was written: the drive is as it was */
  // Its chain in the first FAT (the same clusters, found the same way: the FAT before them is unchanged),
  // then copied into the others
  uint32_t eoc = sfs.fat16 ? 0xFFFF : 0xFFF, c = sw_c0;
  for (uint32_t i = 0; i < sw_n && !sw_err; i++) {
    uint32_t next = i + 1 < sw_n ? shot_next_free(c + 1) : eoc;
    shot_fat_set(sfs.fat, c, next);
    c = next;
  }
  if (!sw_err && !sb_flush()) sw_err = SHOT_WRITE;
  sf_line_at = SHOT_NONE;                          /* the FAT changed under the cache */
  for (uint32_t k = 1; k < sfs.nfat && !sw_err; k++) {
    c = sw_c0;
    for (uint32_t i = 0; i < sw_n && !sw_err; i++) {
      uint32_t next = shot_fat_get(c);
      shot_fat_set(sfs.fat + k * sfs.fatlen, c, next);
      c = next;
    }
  }
  // The folder entry, last
  uint16_t d = sh_dos_date();
  memset(h, 0, 32);
  memcpy(h, "SHOT000 PNG", 11);
  h[4] = (uint8_t)('0' + num / 100); h[5] = (uint8_t)('0' + num / 10 % 10); h[6] = (uint8_t)('0' + num % 10);
  h[11] = 0x20;                                    /* archive */
  h[15] = 0x60;                                    /* 12:00 */
  h[16] = h[18] = h[24] = (uint8_t)d; h[17] = h[19] = h[25] = (uint8_t)(d >> 8);
  h[23] = 0x60;
  h[26] = (uint8_t)sw_c0; h[27] = (uint8_t)(sw_c0 >> 8);
  h[28] = (uint8_t)sw_size; h[29] = (uint8_t)(sw_size >> 8); h[30] = (uint8_t)(sw_size >> 16); h[31] = (uint8_t)(sw_size >> 24);
  for (int i = 0; i < 32; i++) sb_set(sfs.root + slot * 32 + i, h[i], 0xFF);
  if (!sw_err && !sb_flush()) sw_err = SHOT_WRITE;
  shot_hw_busy(-1);
  if (sw_err) return sw_err;
  uint8_t chk[32];                                 /* read back: a chip that ignored us says so here */
  shot_hw_read(sfs.root + slot * 32, chk, 32);
  if (memcmp(chk, h, 32)) return SHOT_WRITE;
  memcpy(name, "SHOT000.PNG", 12);
  name[4] = (char)h[4]; name[5] = (char)h[5]; name[6] = (char)h[6];
  return SHOT_OK;
}
