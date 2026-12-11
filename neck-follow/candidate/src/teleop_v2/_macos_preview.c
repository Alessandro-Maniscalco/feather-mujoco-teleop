#include <libproc.h>
#include <stdatomic.h>
#include <stdint.h>
#include <sys/proc.h>
#include <sys/proc_info.h>

uint64_t preview_atomic_load(const _Atomic uint64_t *value, int order) {
    (void)order;
    return atomic_load(value);
}

void preview_atomic_store(_Atomic uint64_t *value, uint64_t next, int order) {
    (void)order;
    atomic_store(value, next);
}

_Bool preview_atomic_lock_free(size_t size, const _Atomic uint64_t *value) {
    return size == sizeof(uint64_t) && (uintptr_t)value % _Alignof(_Atomic uint64_t) == 0
        && atomic_is_lock_free(value);
}

uint64_t preview_child_start(int pid, int parent) {
    struct proc_bsdinfo info;
    if (proc_pidinfo(pid, PROC_PIDTBSDINFO, 0, &info, sizeof(info)) != sizeof(info)
        || info.pbi_pid != pid || info.pbi_ppid != parent
        || info.pbi_status == SIDL || info.pbi_status == SZOMB
        || info.pbi_flags & PROC_FLAG_INEXIT) {
        return 0;
    }
    return info.pbi_start_tvsec * UINT64_C(1000000) + info.pbi_start_tvusec;
}
