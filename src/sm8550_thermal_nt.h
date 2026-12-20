#pragma once

/* Supplement the freestanding win_hid_irq.h imports when building with
 * versions of the shared headers that lack registry or callback DDIs. */
#ifndef OBJ_PERMANENT
#define OBJ_PERMANENT 0x10U
#endif
#ifndef OBJ_CASE_INSENSITIVE
#define OBJ_CASE_INSENSITIVE 0x40U
#endif
#ifndef OBJ_KERNEL_HANDLE
#define OBJ_KERNEL_HANDLE 0x200U
#endif
#ifndef KEY_QUERY_VALUE
#define KEY_QUERY_VALUE 1U
#endif
#ifndef KEY_SET_VALUE
#define KEY_SET_VALUE 2U
#endif
#ifndef REG_DWORD
#define REG_DWORD 4U
#endif
#ifndef STATUS_INVALID_PARAMETER
#define STATUS_INVALID_PARAMETER ((NTSTATUS)0xC000000DL)
#endif
#ifndef STATUS_INVALID_DEVICE_STATE
#define STATUS_INVALID_DEVICE_STATE ((NTSTATUS)0xC0000184L)
#endif
#ifndef PASSIVE_LEVEL
#define PASSIVE_LEVEL 0
#endif

__if_not_exists(OBJECT_ATTRIBUTES) {
    typedef struct {
        ULONG Length;
        HANDLE RootDirectory;
        PUNICODE_STRING ObjectName;
        ULONG Attributes;
        PVOID SecurityDescriptor;
        PVOID SecurityQualityOfService;
    } OBJECT_ATTRIBUTES;
}
__if_not_exists(PCALLBACK_OBJECT) {
    typedef PVOID PCALLBACK_OBJECT;
}
__if_not_exists(ExCreateCallback) {
    __declspec(dllimport) NTSTATUS NTAPI ExCreateCallback(
        PCALLBACK_OBJECT *, OBJECT_ATTRIBUTES *, BOOLEAN, BOOLEAN);
}
__if_not_exists(ExRegisterCallback) {
    __declspec(dllimport) PVOID NTAPI ExRegisterCallback(
        PCALLBACK_OBJECT, VOID (NTAPI *)(PVOID, PVOID, PVOID), PVOID);
}
__if_not_exists(ExNotifyCallback) {
    __declspec(dllimport) VOID NTAPI ExNotifyCallback(PCALLBACK_OBJECT, PVOID, PVOID);
}
__if_not_exists(ExUnregisterCallback) {
    __declspec(dllimport) VOID NTAPI ExUnregisterCallback(PVOID);
}
__if_not_exists(ZwOpenKey) {
    __declspec(dllimport) NTSTATUS NTAPI ZwOpenKey(HANDLE *, ULONG, OBJECT_ATTRIBUTES *);
}
__if_not_exists(ZwCreateKey) {
    __declspec(dllimport) NTSTATUS NTAPI ZwCreateKey(
        HANDLE *, ULONG, OBJECT_ATTRIBUTES *, ULONG, PUNICODE_STRING, ULONG, PULONG);
}
__if_not_exists(ZwQueryValueKey) {
    __declspec(dllimport) NTSTATUS NTAPI ZwQueryValueKey(
        HANDLE, PUNICODE_STRING, ULONG, PVOID, ULONG, PULONG);
}
__if_not_exists(ZwSetValueKey) {
    __declspec(dllimport) NTSTATUS NTAPI ZwSetValueKey(
        HANDLE, PUNICODE_STRING, ULONG, ULONG, PVOID, ULONG);
}
#ifndef KeGetCurrentIrql
__if_not_exists(KeGetCurrentIrql) {
    __declspec(dllimport) uint8_t NTAPI KeGetCurrentIrql(VOID);
}
#endif
