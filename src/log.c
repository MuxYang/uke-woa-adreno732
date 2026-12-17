/* Non-blocking asynchronous ring-buffer kernel logger to C:\Users\Public\adreno740.log.
 * Caller threads (submit/alloc/DPC/process teardown) NEVER perform synchronous disk I/O:
 * LogPrint() copies into a 256 KiB non-paged circular buffer under a microsecond spinlock
 * (safe at PASSIVE_LEVEL and DISPATCH_LEVEL) and wakes a low-priority background flusher. */
#include "adreno740.h"
#include "a740_idle_wait.h"
#include <stdarg.h>

#define A740_LOG_MAX_BYTES   (4u * 1024u * 1024u)
#define A740_LOG_RING_BYTES  (256u * 1024u)
#define A740_LOG_RING_MASK   (A740_LOG_RING_BYTES - 1u)
#define A740_LOG_CHUNK_BYTES (16u * 1024u)

static HANDLE         g_File = NULL;
static ULONGLONG      g_LogBytes = 0;
static KSPIN_LOCK     g_RingLock;
enum { LogOff, LogBuffering, LogWritable };
static volatile LONG  g_LogState = LogOff;
static PUCHAR         g_RingBuf = NULL;
static ULONG          g_RingHead = 0; /* consumer index */
static ULONG          g_RingTail = 0; /* producer index */
static volatile LONG  g_LogDropped = 0;
static KEVENT         g_LogWakeEvent;
static KEVENT         g_LogFlushEvent;
static KEVENT         g_LogStopEvent;
static KMUTEX         g_LogFlushLock;
static volatile LONG  g_LogFlushRequested = 0;
static volatile LONG  g_LogFlushCompleted = 0;
static HANDLE         g_LogThread = NULL;

static ULONG LogRingDrainChunk(PUCHAR Dst, ULONG Cap)
{
    KIRQL oldIrql;
    ULONG avail, take, first;

    KeAcquireSpinLock(&g_RingLock, &oldIrql);
    if (g_RingBuf == NULL) {
        KeReleaseSpinLock(&g_RingLock, oldIrql);
        return 0u;
    }
    avail = (g_RingTail - g_RingHead) & A740_LOG_RING_MASK;
    take = (avail < Cap) ? avail : Cap;
    if (take > 0u) {
        first = A740_LOG_RING_BYTES - (g_RingHead & A740_LOG_RING_MASK);
        if (first > take) {
            first = take;
        }
        RtlCopyMemory(Dst, g_RingBuf + (g_RingHead & A740_LOG_RING_MASK), first);
        if (take > first) {
            RtlCopyMemory(Dst + first, g_RingBuf, take - first);
        }
        g_RingHead = (g_RingHead + take) & A740_LOG_RING_MASK;
    }
    KeReleaseSpinLock(&g_RingLock, oldIrql);
    return take;
}

static BOOLEAN LogWriteFileBytes(const UCHAR *Buf, ULONG Len)
{
    IO_STATUS_BLOCK iosb;
    LARGE_INTEGER off;

    if (g_File == NULL || Len == 0u || g_LogBytes >= A740_LOG_MAX_BYTES) {
        return FALSE;
    }
    if (g_LogBytes + Len > A740_LOG_MAX_BYTES) {
        Len = (ULONG)(A740_LOG_MAX_BYTES - g_LogBytes);
        if (Len == 0u) {
            return FALSE;
        }
    }
    off.QuadPart = (LONGLONG)g_LogBytes;
    if (NT_SUCCESS(ZwWriteFile(g_File, NULL, NULL, NULL, &iosb, (PVOID)Buf, Len, &off, NULL))) {
        g_LogBytes += iosb.Information;
        return iosb.Information != 0;
    }
    return FALSE;
}

static BOOLEAN LogIsAutoChkComplete(VOID)
{
    UNICODE_STRING name;
    OBJECT_ATTRIBUTES oa;
    HANDLE hEvt = NULL;

    /* services.exe creates SC_AutoStartComplete only after smss.exe finishes
     * BootExecute (autochk.exe). Checking for this event guarantees Adreno740.sys
     * holds zero open handles on C: while autochk locks the volume to clear any
     * NTFS dirty bit, while succeeding immediately on post-boot driver reloads. */
    RtlInitUnicodeString(&name, L"\\BaseNamedObjects\\SC_AutoStartComplete");
    InitializeObjectAttributes(&oa, &name, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (NT_SUCCESS(ZwOpenEvent(&hEvt, SYNCHRONIZE, &oa))) {
        ZwClose(hEvt);
        return TRUE;
    }
    return FALSE;
}

#ifdef ADRENO_TARGET_UKE
static const WCHAR kLogName[] = L"\\??\\C:\\Users\\Public\\adreno732.log";
static const WCHAR kPrevName[] = L"\\??\\C:\\Users\\Public\\adreno732_prev.log";
#else
static const WCHAR kLogName[] = L"\\??\\C:\\Users\\Public\\adreno740.log";
static const WCHAR kPrevName[] = L"\\??\\C:\\Users\\Public\\adreno740.prev.log";
#endif

static VOID LogRotatePrevious(VOID)
{
    UNICODE_STRING curName;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK iosb;
    HANDLE hOld = NULL;
    DECLSPEC_ALIGN(8) UCHAR buf[FIELD_OFFSET(FILE_RENAME_INFORMATION, FileName) + sizeof(kPrevName)];
    PFILE_RENAME_INFORMATION ri = (PFILE_RENAME_INFORMATION)buf;

    RtlInitUnicodeString(&curName, kLogName);
    InitializeObjectAttributes(&oa, &curName, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (!NT_SUCCESS(ZwCreateFile(&hOld,
                                 DELETE | SYNCHRONIZE,
                                 &oa, &iosb, NULL,
                                 FILE_ATTRIBUTE_NORMAL,
                                 FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                                 FILE_OPEN,
                                 FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE,
                                 NULL, 0))) {
        return;
    }
    RtlZeroMemory(buf, sizeof(buf));
    ri->ReplaceIfExists = TRUE;
    ri->RootDirectory = NULL;
    ri->FileNameLength = (ULONG)(sizeof(kPrevName) - sizeof(WCHAR));
    RtlCopyMemory(ri->FileName, kPrevName, ri->FileNameLength);
    (void)ZwSetInformationFile(hOld, &iosb, ri,
                               (ULONG)(FIELD_OFFSET(FILE_RENAME_INFORMATION, FileName) + ri->FileNameLength),
                               FileRenameInformation);
    ZwClose(hOld);
}

static BOOLEAN LogOpenFileDeferred(VOID)
{
    UNICODE_STRING name;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK iosb;
    LogRotatePrevious();
    RtlInitUnicodeString(&name, kLogName);
    InitializeObjectAttributes(&oa, &name, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    /* If rotation fails, preserve the existing file and append if possible. */
    /* Background LogWriterThread performs all ZwWriteFile calls off the GPU hot path,
     * so FILE_WRITE_THROUGH adds zero submit/DPC latency while ensuring logs survive hard resets. */
    if (!NT_SUCCESS(ZwCreateFile(&g_File,
                                 FILE_GENERIC_WRITE | SYNCHRONIZE,
                                 &oa, &iosb, NULL,
                                 FILE_ATTRIBUTE_NORMAL,
                                 FILE_SHARE_READ | FILE_SHARE_WRITE,
                                 FILE_OPEN_IF,
                                 FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE | FILE_WRITE_THROUGH,
                                 NULL, 0))) {
        g_File = NULL;
    } else if (iosb.Information == FILE_OPENED) {
        FILE_STANDARD_INFORMATION info;
        if (NT_SUCCESS(ZwQueryInformationFile(g_File, &iosb, &info, sizeof(info), FileStandardInformation))) {
            g_LogBytes = (ULONGLONG)info.EndOfFile.QuadPart;
        } else {
            ZwClose(g_File);
            g_File = NULL;
        }
    }

    return g_File != NULL;
}

static KSTART_ROUTINE LogWriterThread;
static VOID LogWriterThread(PVOID Ctx)
{
    PUCHAR chunk;
    PVOID waits[2];
    LARGE_INTEGER timeout;
    LONGLONG deadline = 0;

    UNREFERENCED_PARAMETER(Ctx);
    chunk = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, A740_LOG_CHUNK_BYTES, A740_POOL_TAG);
    if (chunk == NULL) {
        InterlockedExchange(&g_LogState, LogOff);
        PsTerminateSystemThread(STATUS_NO_MEMORY);
        return;
    }

    /* Keep the ring intact until boot-time volume checks release the disk. */
    ULONGLONG start = KeQueryInterruptTime();
    ULONG attempts = 0;
    timeout.QuadPart = -10000000LL;
    while (attempts < 10u && !KeReadStateEvent(&g_LogStopEvent)) {
        if (LogIsAutoChkComplete() || KeQueryInterruptTime() - start >= 1800000000ULL) {
            ++attempts;
            if (LogOpenFileDeferred()) break;
        }
        if (KeWaitForSingleObject(&g_LogStopEvent, Executive, KernelMode, FALSE, &timeout) == STATUS_SUCCESS) break;
    }
    if (g_File == NULL) {
        InterlockedExchange(&g_LogState, LogOff);
        ExFreePoolWithTag(chunk, A740_POOL_TAG);
        PsTerminateSystemThread(attempts == 10u ? STATUS_DEVICE_NOT_READY : STATUS_SUCCESS);
        return;
    }
    InterlockedCompareExchange(&g_LogState, LogWritable, LogBuffering);
    waits[0] = &g_LogStopEvent;
    waits[1] = &g_LogWakeEvent;
    for (;;) {
        LONG request = InterlockedCompareExchange(&g_LogFlushRequested, 0, 0);
        BOOLEAN explicitFlush = request != InterlockedCompareExchange(&g_LogFlushCompleted, 0, 0);
        BOOLEAN stopping = KeReadStateEvent(&g_LogStopEvent) != 0;
        ULONG got = 0;
        ULONG budget = A740_LOG_RING_BYTES;

        /* A full ring bounds the work before checking the dirty deadline again. */
        while (budget != 0 && (got = LogRingDrainChunk(chunk, A740_LOG_CHUNK_BYTES)) != 0u) {
            budget = got < budget ? budget - got : 0;
            if (LogWriteFileBytes(chunk, got) && deadline == 0) {
                deadline = A740LogMarkDirty(deadline, (LONGLONG)KeQueryInterruptTime());
            }
        }
        LONGLONG remaining = A740LogFlushRemaining(deadline, (LONGLONG)KeQueryInterruptTime());
        if (explicitFlush || remaining == 0 || (stopping && deadline != 0)) {
            IO_STATUS_BLOCK iosb;
            (void)ZwFlushBuffersFile(g_File, &iosb);
            deadline = 0;
            remaining = -1;
        }
        if (explicitFlush) {
            InterlockedExchange(&g_LogFlushCompleted, request);
            KeSetEvent(&g_LogFlushEvent, 0, FALSE);
        }
        if (budget == 0) {
            continue;
        }
        if (stopping) {
            break;
        }
        timeout.QuadPart = -remaining;
        (void)KeWaitForMultipleObjects(2u, waits, WaitAny, Executive, KernelMode, FALSE,
                                       remaining < 0 ? NULL : &timeout, NULL);
    }
    ExFreePoolWithTag(chunk, A740_POOL_TAG);
    PsTerminateSystemThread(STATUS_SUCCESS);
}


VOID LogOpen(VOID)
{
    OBJECT_ATTRIBUTES oa;

    KeInitializeSpinLock(&g_RingLock);
    KeInitializeMutex(&g_LogFlushLock, 0);
    KeInitializeEvent(&g_LogWakeEvent, SynchronizationEvent, FALSE);
    KeInitializeEvent(&g_LogFlushEvent, SynchronizationEvent, FALSE);
    KeInitializeEvent(&g_LogStopEvent, NotificationEvent, FALSE);
    g_LogBytes = 0;
    g_RingHead = 0;
    g_RingTail = 0;
    g_LogDropped = 0;
    g_LogFlushRequested = 0;
    g_LogFlushCompleted = 0;

    g_RingBuf = (PUCHAR)ExAllocatePool2(POOL_FLAG_NON_PAGED, A740_LOG_RING_BYTES, A740_POOL_TAG);
    if (g_RingBuf != NULL) {
        InitializeObjectAttributes(&oa, NULL, OBJ_KERNEL_HANDLE, NULL, NULL);
        InterlockedExchange(&g_LogState, LogBuffering);
        if (!NT_SUCCESS(PsCreateSystemThread(&g_LogThread, SYNCHRONIZE, &oa, NULL, NULL, LogWriterThread, NULL))) {
            InterlockedExchange(&g_LogState, LogOff);
            g_LogThread = NULL;
            ExFreePoolWithTag(g_RingBuf, A740_POOL_TAG);
            g_RingBuf = NULL;
        }
    }
}

VOID LogFlush(VOID)
{
    LARGE_INTEGER timeout;
    /* During BootExecute the writer intentionally cannot service disk flushes.
     * Never delay DriverEntry or start/power callbacks waiting for services.exe. */
    if (KeGetCurrentIrql() != PASSIVE_LEVEL ||
        InterlockedCompareExchange(&g_LogState, 0, 0) != LogWritable) {
        return;
    }
    KeWaitForSingleObject(&g_LogFlushLock, Executive, KernelMode, FALSE, NULL);
    KeClearEvent(&g_LogFlushEvent);
    LONG request = InterlockedIncrement(&g_LogFlushRequested);
    KeSetEvent(&g_LogWakeEvent, 0, FALSE);
    LONGLONG deadline = (LONGLONG)KeQueryInterruptTime() + 5000000LL;
    do {
        timeout.QuadPart = (LONGLONG)KeQueryInterruptTime() - deadline;
        if (timeout.QuadPart >= 0 ||
            KeWaitForSingleObject(&g_LogFlushEvent, Executive, KernelMode, FALSE, &timeout) == STATUS_TIMEOUT) {
            break;
        }
    } while (request != InterlockedCompareExchange(&g_LogFlushCompleted, 0, 0));
    KeReleaseMutex(&g_LogFlushLock, FALSE);
}

VOID LogClose(VOID)
{
    KIRQL irql;
    KeAcquireSpinLock(&g_RingLock, &irql);
    InterlockedExchange(&g_LogState, LogOff);
    KeReleaseSpinLock(&g_RingLock, irql);
    if (g_LogThread != NULL) {
        KeSetEvent(&g_LogStopEvent, 0, FALSE);
        KeSetEvent(&g_LogWakeEvent, 0, FALSE);
        (void)ZwWaitForSingleObject(g_LogThread, FALSE, NULL);
        ZwClose(g_LogThread);
        g_LogThread = NULL;
    }
    {
        KIRQL oldIrql;
        PUCHAR ring;
        KeAcquireSpinLock(&g_RingLock, &oldIrql);
        ring = g_RingBuf;
        g_RingBuf = NULL;
        KeReleaseSpinLock(&g_RingLock, oldIrql);
        if (ring != NULL) {
            ExFreePoolWithTag(ring, A740_POOL_TAG);
        }
    }
    if (g_File != NULL) {
        ZwClose(g_File);
        g_File = NULL;
    }
}

VOID LogPrint(_In_z_ _Printf_format_string_ PCSTR Fmt, ...)
{
    va_list args;
    CHAR text[512];
    SIZE_T length = 0;
    NTSTATUS st;
    KIRQL oldIrql;

    if (KeGetCurrentIrql() > DISPATCH_LEVEL || ReadAcquire(&g_LogState) == LogOff) {
        return;
    }
    va_start(args, Fmt);
    st = RtlStringCbVPrintfA(text, sizeof(text), Fmt, args);
    va_end(args);
    if (!NT_SUCCESS(st) && st != STATUS_BUFFER_OVERFLOW) {
        return;
    }
    if (!NT_SUCCESS(RtlStringCbLengthA(text, sizeof(text), &length)) || length == 0) {
        return;
    }

    KeAcquireSpinLock(&g_RingLock, &oldIrql);
    if (g_LogState != LogOff && g_RingBuf != NULL) {
        ULONG used = (g_RingTail - g_RingHead) & A740_LOG_RING_MASK;
        ULONG freeSpace = (A740_LOG_RING_BYTES - 1u) - used;
        if (length <= freeSpace) {
            ULONG first = A740_LOG_RING_BYTES - (g_RingTail & A740_LOG_RING_MASK);
            if (first > (ULONG)length) {
                first = (ULONG)length;
            }
            RtlCopyMemory(g_RingBuf + (g_RingTail & A740_LOG_RING_MASK), text, first);
            if ((ULONG)length > first) {
                RtlCopyMemory(g_RingBuf, text + first, (ULONG)length - first);
            }
            g_RingTail = (g_RingTail + (ULONG)length) & A740_LOG_RING_MASK;
            if (used == 0u && g_LogState == LogWritable) {
                KeSetEvent(&g_LogWakeEvent, IO_NO_INCREMENT, FALSE);
            }
        } else {
            InterlockedIncrement(&g_LogDropped);
        }
    }
    KeReleaseSpinLock(&g_RingLock, oldIrql);
}
