/* A minimal QEMU TCG plugin (qemu 6.2 plugin API): the number of guest instructions executed, printed at exit as `INSNS <n>`.
   Build: gcc -shared -fPIC -O2 -I<dir with qemu-plugin.h> $(pkg-config --cflags glib-2.0) -o libinsncount.so insncount.c
   Run:   qemu-system-arm ... -plugin ./libinsncount.so
   qemu-plugin.h is QEMU's (GPL-2.0), from the v6.2.0 tag: include/qemu/qemu-plugin.h. */
#include <stdio.h>
#include <stdint.h>
#include <qemu-plugin.h>
QEMU_PLUGIN_EXPORT int qemu_plugin_version = QEMU_PLUGIN_VERSION;
static uint64_t count;
static void tb_exec(unsigned int cpu_index, void *udata) { __atomic_add_fetch(&count, (uint64_t)(uintptr_t)udata, __ATOMIC_RELAXED); }
static void tb_trans(qemu_plugin_id_t id, struct qemu_plugin_tb *tb) {
    size_t n = qemu_plugin_tb_n_insns(tb);
    qemu_plugin_register_vcpu_tb_exec_cb(tb, tb_exec, QEMU_PLUGIN_CB_NO_REGS, (void *)(uintptr_t)n);
}
static void at_exit(qemu_plugin_id_t id, void *p) { fprintf(stderr, "INSNS %llu\n", (unsigned long long)count); }
QEMU_PLUGIN_EXPORT int qemu_plugin_install(qemu_plugin_id_t id, const qemu_info_t *info, int argc, char **argv) {
    qemu_plugin_register_vcpu_tb_trans_cb(id, tb_trans);
    qemu_plugin_register_atexit_cb(id, at_exit, NULL);
    return 0;
}
