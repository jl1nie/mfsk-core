/* insncount.c plus a histogram: instructions executed per translation block, written at exit to the file named by the plugin argument (`-plugin ./libinsnhist.so,out=<file>`)
   as `<tb address hex> <instructions executed>` lines. `nm -n` the ELF to turn the addresses into functions. */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <qemu-plugin.h>
QEMU_PLUGIN_EXPORT int qemu_plugin_version = QEMU_PLUGIN_VERSION;
typedef struct { uint64_t pc, n, hits; } Tb;
static Tb tbs[1 << 18];
static size_t ntb;
static const char *out = "insnhist.txt";
static void tb_exec(unsigned int cpu_index, void *udata) { __atomic_add_fetch(&((Tb *)udata)->hits, 1, __ATOMIC_RELAXED); }
static void tb_trans(qemu_plugin_id_t id, struct qemu_plugin_tb *tb) {
    if (ntb >= sizeof(tbs) / sizeof(tbs[0])) return;
    Tb *t = &tbs[ntb++];
    t->pc = qemu_plugin_tb_vaddr(tb);
    t->n = qemu_plugin_tb_n_insns(tb);
    qemu_plugin_register_vcpu_tb_exec_cb(tb, tb_exec, QEMU_PLUGIN_CB_NO_REGS, t);
}
static void at_exit(qemu_plugin_id_t id, void *p) {
    FILE *f = fopen(out, "w");
    uint64_t total = 0;
    for (size_t i = 0; i < ntb; i++) { total += tbs[i].n * tbs[i].hits; if (f && tbs[i].hits) fprintf(f, "%llx %llu\n", (unsigned long long)tbs[i].pc, (unsigned long long)(tbs[i].n * tbs[i].hits)); }
    if (f) fclose(f);
    fprintf(stderr, "INSNS %llu\n", (unsigned long long)total);
}
QEMU_PLUGIN_EXPORT int qemu_plugin_install(qemu_plugin_id_t id, const qemu_info_t *info, int argc, char **argv) {
    for (int i = 0; i < argc; i++) if (!strncmp(argv[i], "out=", 4)) out = argv[i] + 4;
    qemu_plugin_register_vcpu_tb_trans_cb(id, tb_trans);
    qemu_plugin_register_atexit_cb(id, at_exit, NULL);
    return 0;
}
