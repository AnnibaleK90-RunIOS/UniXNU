/** @file
  UEFI-owned USB fastboot/log channel (QCOM EFI_USB_DEVICE_PROTOCOL).
  The USB controller stays with UEFI; XNU only writes into the log ring.
**/
#include "Internal.h"

#define USB_EP_OUT 0x01
#define USB_EP_IN  0x81

typedef struct {
  UINT64 Revision;
  VOID *Start;
  EFI_STATUS (*Send)(UINT8 Endpoint, UINT64 Size, VOID *Buffer);
  EFI_STATUS (EFIAPI *HandleEvent)(UINT32 *Event, UINT64 *Size, VOID *Data);
  EFI_STATUS (EFIAPI *AllocateTransferBuffer)(UINT64 Size, VOID **Buffer);
  EFI_STATUS (EFIAPI *FreeTransferBuffer)(VOID *Buffer);
  EFI_STATUS (*Stop)(VOID);
  EFI_STATUS (*AbortXfer)(UINT8 Endpoint);
  EFI_STATUS (EFIAPI *SetEndpointStallState)(UINT8 Endpoint, UINT8 State);
  EFI_STATUS (*StartEx)(VOID *Set);
} QCOM_USB_PROTOCOL;

typedef struct {
  UINT32 Status;
  UINT8 EndpointIndex;
  UINT64 BytesCompleted;
  VOID *DataBuffer;
} QCOM_USB_XFER;

typedef union {
  UINT32 DeviceState;
  QCOM_USB_XFER Transfer;
  UINT64 Raw[8];
} QCOM_USB_EVENT_DATA;

typedef struct {
  const VOID *DeviceDescriptor;
  const VOID **Descriptors;
  const VOID *SSDeviceDescriptor;
  const VOID **SSDescriptors;
  const VOID *DeviceQualifier;
  const VOID *Bos;
  UINT8 StringCount;
  const VOID **Strings;
} QCOM_USB_DESC_SET;

static VOID EFIAPI UsbDummyNotify (EFI_EVENT Event, VOID *Context) { (void)Event; (void)Context; }

static EFI_GUID mUsbGuid = { 0xd9d9ce48, 0x44b8, 0x4f49, { 0x8e, 0x3e, 0x2a, 0x3b, 0x92, 0x7d, 0xc6, 0xc1 } };
static EFI_GUID mUsbInitGuid = { 0x1c0cffce, 0xfc8d, 0x4e44, { 0x8c, 0x78, 0x9c, 0x9e, 0x5b, 0x53, 0x0d, 0x36 } };

static QCOM_USB_PROTOCOL *mUsb;
static UINT8 *mRx, *mTx;
static BOOLEAN mOutPending, mInPending, mReady, mConnected, mPendingReset, mCrashPending, mBootRequested;
static UINT8 mReply[32768];
static UINTN mReplyLen;
static struct { UINTN Off, Len; } mSeg[512];
static UINTN mSegCount, mSegIndex;
static CHAR8 mLog[16384];
static UINTN mLogLen;

static const UINT8 mDevDesc[18] = { 18, 1, 0x10, 0x02, 0, 0, 0, 64, 0xd1, 0x18, 0x0d, 0xd0, 0x00, 0x01, 1, 2, 3, 1 };
static const UINT8 mSSDevDesc[18] = { 18, 1, 0x00, 0x03, 0, 0, 0, 9, 0xd1, 0x18, 0x0d, 0xd0, 0x00, 0x01, 1, 2, 3, 1 };
static const UINT8 mCfgDesc[32] = {
  9, 2, 32, 0, 1, 1, 0, 0x80, 0x50,
  9, 4, 0, 0, 2, 0xff, 0x42, 0x03, 4,
  7, 5, USB_EP_IN, 2, 0x00, 0x02, 0,
  7, 5, USB_EP_OUT, 2, 0x00, 0x02, 0,
};
static const UINT8 mSSCfgDesc[44] = {
  9, 2, 44, 0, 1, 1, 0, 0x80, 0x10,
  9, 4, 0, 0, 2, 0xff, 0x42, 0x03, 4,
  7, 5, USB_EP_IN, 2, 0x00, 0x04, 0,   6, 0x30, 4, 0, 0, 0,
  7, 5, USB_EP_OUT, 2, 0x00, 0x04, 0,  6, 0x30, 4, 0, 0, 0,
};
static const UINT8 mQualifier[10] = { 10, 6, 0x00, 0x02, 0xff, 0xff, 0xff, 64, 1, 0 };
static const UINT8 mBos[42] = {
  5, 0x0f, 42, 0, 3,
  7, 0x10, 0x02, 0x06, 0, 0, 0,
  10, 0x10, 0x03, 0x00, 0x0e, 0x00, 0x01, 0x07, 0x65, 0x00,
  20, 0x10, 0x0a, 0x00, 0x01, 0, 0, 0, 0x00, 0x11, 0, 0, 0x30, 0x40, 0x0a, 0x00, 0xb0, 0x40, 0x0a, 0x00,
};
static const UINT8 mStr0[4] = { 4, 3, 0x09, 0x04 };
static const UINT8 mStrMfr[10] = { 10, 3, 'U',0,'n',0,'i',0 };
static const UINT8 mStrProd[24] = { 24, 3, 'U',0,'n',0,'i',0,'X',0,'N',0,'U',0,' ',0,'U',0,'S',0,'B',0 };
static const UINT8 mStrSer[22] = { 22, 3, 'K',0,'9',0,'0',0,'U',0,'E',0,'F',0,'I',0,'0',0,'1',0 };
static const UINT8 mStrIface[18] = { 18, 3, 'f',0,'a',0,'s',0,'t',0,'b',0,'o',0,'o',0,'t',0 };

VOID
UniXNUUsbLogAppend (
  IN CONST CHAR8  *Data,
  IN UINTN        Size
  )
{
  if (Size > sizeof (mLog)) {
    Data += Size - sizeof (mLog);
    Size = sizeof (mLog);
  }
  if (Size == 0) return;
  if (mLogLen + Size > sizeof (mLog)) {
    UINTN drop = mLogLen + Size - sizeof (mLog);
    if (drop >= mLogLen) mLogLen = 0;
    else { CopyMem (mLog, mLog + drop, mLogLen - drop); mLogLen -= drop; }
  }
  CopyMem (mLog + mLogLen, Data, Size);
  mLogLen += Size;
}

static void
UsbReplyReset (VOID)
{
  mReplyLen = 0;
  mSegCount = 0;
  mSegIndex = 0;
}

static void UsbReplyData (IN CONST CHAR8 *Text, IN UINTN Len);

static void
UsbReplyText (
  IN CONST CHAR8  *Text
  )
{
  CHAR8 Header[64];
  UINTN n = AsciiStrLen (Text);
  if (n > sizeof (Header)) n = sizeof (Header);
  ZeroMem (Header, sizeof (Header));
  CopyMem (Header, Text, n);
  UsbReplyData (Header, sizeof (Header));
}

static void
UsbReplyData (
  IN CONST CHAR8  *Text,
  IN UINTN        Len
  )
{
  if (mReplyLen >= sizeof (mReply)) return;
  if (Len > sizeof (mReply) - mReplyLen) Len = sizeof (mReply) - mReplyLen;
  if (Len == 0) return;
  CopyMem (mReply + mReplyLen, Text, Len);
  if (mSegCount < 512) { mSeg[mSegCount].Off = mReplyLen; mSeg[mSegCount].Len = Len; mSegCount++; }
  mReplyLen += Len;
}

/* PMK8550 SID 0 SDAM 0x7148 selects LK fastboot across the warm reset. */
static BOOLEAN
SpmiObsrvRead (UINTN Channel, UINT8 Reg, UINT8 *Buf, UINT32 Count)
{
  UINTN Base;
  UINT32 Opc, Status, Data[2];
  UINTN i;
  if (Count == 0 || Count > 8) return FALSE;
  Base = 0x0c440000ULL + 0x20ULL * Channel;
  Opc = (Count > 4) ? 1U : 13U;
  *(volatile UINT32 *)(Base + 0x00) = (Opc << 27) | (((UINT32)Reg & 0xffU) << 4) | (Count - 1U);
  Status = 0;
  for (i = 0; i < 4000; i++) {
    Status = *(volatile UINT32 *)(Base + 0x08);
    if (Status & 1U) break;
  }
  if (!(Status & 1U) || (Status & 0x0eU)) return FALSE;
  Data[0] = *(volatile UINT32 *)(Base + 0x18);
  Data[1] = (Count > 4) ? *(volatile UINT32 *)(Base + 0x1c) : 0;
  for (i = 0; i < Count; i++) Buf[i] = (UINT8)(Data[i / 4] >> (8 * (i % 4)));
  return TRUE;
}

static BOOLEAN
UniXNUWriteFastbootReason (VOID)
{
  UINT32 Channels, n, Map, Status;
  if (*(volatile UINT32 *)(0x0c400000ULL + 0x000) < 0x70000000U) return FALSE;
  Channels = *(volatile UINT32 *)(0x0c400000ULL + 0x004) & 0x7ffU;
  if (Channels == 0 || Channels > 1024) Channels = 1024;
  for (n = 0; n < Channels; n++) {
    UINT8 Orig = 0, Readback = 0;
    UINTN WriteBase;
    Map = *(volatile UINT32 *)(0x0c400000ULL + 0x2000ULL + 4ULL * n);
    if (((Map >> 8) & 0xfffU) != 0x071U) continue;
    if ((*(volatile UINT32 *)(0x0c400000ULL + 0x2d000ULL + 4ULL * n) & 0x7U) != 0) continue;
    if (!SpmiObsrvRead (n, 0x48, &Orig, 1)) return FALSE;
    WriteBase = 0x0c500000ULL + 0x1000ULL * n;
    *(volatile UINT32 *)(WriteBase + 0x10) = (UINT32)((Orig & 1U) | 4U);
    *(volatile UINT32 *)(WriteBase + 0x00) = 0x48U << 4;
    Status = 0;
    for (UINTN i = 0; i < 4000; i++) {
      Status = *(volatile UINT32 *)(WriteBase + 0x08);
      if (Status & 1U) break;
    }
    if (!(Status & 1U) || (Status & 0x0eU)) return FALSE;
    return SpmiObsrvRead (n, 0x48, &Readback, 1) && Readback == (UINT8)((Orig & 1U) | 4U);
  }
  return FALSE;
}

static VOID
UsbHandleCommand (
  IN UINT8  *Buf,
  IN UINTN  Len
  )
{
  CHAR8 Cmd[96];
  if (Len >= sizeof (Cmd)) Len = sizeof (Cmd) - 1;
  CopyMem (Cmd, Buf, Len);
  Cmd[Len] = 0;

  UsbReplyReset ();
  if (AsciiStrnCmp (Cmd, "oem log", 7) == 0) {
    CHAR8 Hdr[64];
    UINTN Off = 0;
    /* USB fastboot carries INFO text inline in the 64-byte status packet (up to 60
     * characters per packet); there is no separate length/data stage. */
    while (Off < mLogLen && mReplyLen + 64 < sizeof (mReply) && mSegCount + 1 < 512) {
      UINTN Chunk = mLogLen - Off;
      if (Chunk > 60) {
        Chunk = 60;
        while (Chunk > 0 && mLog[Off + Chunk - 1] != '\n') Chunk--;
        if (Chunk == 0) Chunk = 60;
      }
      ZeroMem (Hdr, sizeof (Hdr));
      CopyMem (Hdr, "INFO", 4);
      CopyMem (Hdr + 4, mLog + Off, Chunk);
      UsbReplyData (Hdr, 64);
      Off += Chunk;
    }
    UsbReplyText ("OKAY");
  } else if (AsciiStrnCmp (Cmd, "getvar:", 7) == 0) {
    const CHAR8 *Var = Cmd + 7;
    if (AsciiStrCmp (Var, "version-bootloader") == 0) UsbReplyText ("OKAYUniXNU");
    else if (AsciiStrCmp (Var, "product") == 0) UsbReplyText ("OKAYannibale");
    else if (AsciiStrCmp (Var, "serialno") == 0) UsbReplyText ("OKAY35a6698b");
    else if (AsciiStrCmp (Var, "version-baseband") == 0) UsbReplyText ("OKAY");
    else UsbReplyText ("OKAY");
  } else if (AsciiStrCmp (Cmd, "oem continue") == 0 || AsciiStrCmp (Cmd, "oem boot") == 0) {
    mBootRequested = TRUE;
    UsbReplyText ("OKAY");
  } else if (AsciiStrCmp (Cmd, "reboot-bootloader") == 0 || AsciiStrCmp (Cmd, "reboot-fastboot") == 0) {
    if (!UniXNUWriteFastbootReason ()) {
      UsbReplyText ("FAILfastboot reason write failed");
    } else {
      UsbReplyText ("OKAY");
      /* Reset only after the OKAY packet has actually been read by the host. */
      mPendingReset = TRUE;
    }
  } else if (AsciiStrnCmp (Cmd, "download:", 9) == 0) {
    UsbReplyText ("FAILdownload not supported in UEFI server");
  } else {
    UsbReplyText ("FAILunknown command");
  }
}

static VOID
UsbDrainEvents (
  VOID
  )
{
  for (UINTN i = 0; i < 32; i++) {
    UINT32 Event = 0;
    UINT64 Size = 0;
    QCOM_USB_EVENT_DATA Data;
    ZeroMem (&Data, sizeof (Data));
    if (EFI_ERROR (mUsb->HandleEvent (&Event, &Size, &Data))) break;
    if (Event == 0) break;
    if (Event == 2) { /* transfer notification */
      if (Data.Transfer.EndpointIndex == USB_EP_IN) {
        if (mInPending) mInPending = FALSE;
      } else if (Data.Transfer.EndpointIndex == USB_EP_OUT) {
        if (!mOutPending) continue;
        mOutPending = FALSE;
        if (Data.Transfer.Status == 1 /* CompleteOK */ && Data.Transfer.BytesCompleted > 0) {
          UsbHandleCommand (mRx, (UINTN)Data.Transfer.BytesCompleted);
        }
      }
    } else if (Event == 1) { /* device state: 0 connected, 1 disconnected */
      mConnected = (Data.DeviceState == 0);
      if (!mConnected) { mOutPending = FALSE; mInPending = FALSE; }
    }
  }
}

VOID
UniXNUUsbPoll (
  VOID
  )
{
  if (!mReady) return;
  UsbDrainEvents ();
  /* No endpoint transfer before the USB device protocol reports a connected state;
   * sending earlier only fills the screen with "physical endpoint not configured". */
  if (!mConnected) return;
  if (!mInPending && mSegIndex < mSegCount) {
    UINTN Chunk = mSeg[mSegIndex].Len;
    if (Chunk > 4096) Chunk = 4096;
    CopyMem (mTx, mReply + mSeg[mSegIndex].Off, Chunk);
    if (!EFI_ERROR (mUsb->Send (USB_EP_IN, Chunk, mTx))) {
      mInPending = TRUE;
      mSegIndex++;
    }
  }
  /* Keep the OUT request armed even while an IN reply is in flight: the host
   * may send the next fastboot command as soon as it has read the reply. */
  if (!mOutPending) {
    if (!EFI_ERROR (mUsb->Send (USB_EP_OUT, 64, mRx))) mOutPending = TRUE;
  }
  if (mPendingReset && !mInPending && mSegIndex >= mSegCount) {
    /* The generic UEFI ResetSystem path asks for a GPIO protocol that is not present
     * on this platform; go straight to PSCI SYSTEM_RESET (SMC on annibale). */
    register UINT64 x0 __asm__ ("x0") = 0x84000009ULL; /* PSCI_SYSTEM_RESET */
    __asm__ volatile ("smc #0" : "+r" (x0)
                      : : "x1", "x2", "x3", "x4", "x5", "x6", "x7", "x8", "x9", "x10",
                          "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
    for (;;) { __asm__ volatile ("wfi"); }
  }
}

static VOID
UniXNUUsbReadCrashRing (VOID)
{
  typedef struct {
    volatile UINT32 Magic, Version, Flags, WritePos;
    volatile UINT64 Total, PanicCaller, Reserved;
  } CRASH_HDR;
  CRASH_HDR *h = (CRASH_HDR *)(UINTN)0xA3500000ULL;
  UINTN cap = 0x3F000U - 64U;
  UniXNULog ("crash ring: magic=%08x flags=%x total=%llu", h->Magic, h->Flags, h->Total);
  {
    typedef struct {
      volatile UINT32 Magic, Length;
      volatile UINT64 Caller;
      volatile CHAR8 Message[512];
    } PANIC_RECORD;
    PANIC_RECORD *r = (PANIC_RECORD *)(UINTN)(0xA3500000ULL + 0x3F000ULL);
    {
      CHAR8 RawMsg[65];
      UINTN RawLen = r->Length < 64U ? r->Length : 64U;
      for (UINTN i = 0; i < RawLen; i++) {
        CHAR8 c = (CHAR8)r->Message[i];
        RawMsg[i] = (c >= 0x20 && c < 0x7f) ? c : '.';
      }
      RawMsg[RawLen] = 0;
      UniXNULog ("panic record raw: magic=%08x len=%u caller=%llx msg=%a", r->Magic, (UINT32)r->Length, r->Caller, RawMsg);
    }
    {
      CHAR8 First = (CHAR8)r->Message[0];
      BOOLEAN plausible0 = (r->Length > 8U) && (r->Length < sizeof (r->Message)) &&
                        (First == 'f' || First == 'F' || First == 'w' || First == 'W' || First == 'r' || First == 'R');
      if (plausible0) {
        r->Magic = 0x50414E43U;
      }
    }
    BOOLEAN plausible = (r->Magic == 0x50414E43U);
    if (r->Magic == 0x50414E43U || plausible) {
      UINTN n = r->Length < sizeof (r->Message) ? r->Length : sizeof (r->Message) - 1;
      CHAR8 line[64];
      UINTN m = AsciiSPrint (line, sizeof (line), "---- kernel panic record (caller=%llx) ----\n", r->Caller);
      UniXNUUsbLogAppend (line, m);
      UniXNUUsbLogAppend ((CONST CHAR8 *)r->Message, n);
      UniXNUUsbLogAppend ("\n---- end kernel panic record ----\n", 34);
      mCrashPending = TRUE;
      r->Magic = 0;
    }
  }
  /* Tolerate corruption of the low magic byte while debugging the ring. */
  if (h->Magic != 0x554E5843U && (h->Magic & 0xFFFFFF00U) != 0x554E5800U) {
    UniXNULog ("crash ring: magic mismatch, raw=%08x", h->Magic);
    return;
  }
  if (h->Total > 0 && h->Total <= 0x40000U * 16U) {
    UINT64 total = h->Total;
    UINTN count = total > 12000 ? 12000 : (UINTN)total;
    UINT64 first = total - count;
    CHAR8 line[64];
    UINTN n = AsciiSPrint (line, sizeof (line), "---- kernel crash log (%u bytes) ----\n", (UINT32)count);
    UniXNUUsbLogAppend (line, n);
    for (UINTN i = 0; i < count; i += 256) {
      UINTN chunk = count - i > 256 ? 256 : count - i;
      CHAR8 buf[256];
      for (UINTN j = 0; j < chunk; j++) {
        UINT64 p = (first + i + j) % cap;
        buf[j] = ((CONST CHAR8 *)h)[64 + p];
      }
      UniXNUUsbLogAppend (buf, chunk);
    }
    UniXNUUsbLogAppend ("\n---- end kernel crash log ----\n", 32);
    mCrashPending = TRUE;
  }
  h->Magic = 0;
}

static VOID
UniXNUUsbStart (
  VOID
  )
{
  EFI_EVENT InitEvent;
  QCOM_USB_DESC_SET Set;
  const VOID *Cfg = mCfgDesc;
  const VOID *SSCfg = mSSCfgDesc;
  static const VOID *Strings[5] = { mStr0, mStrMfr, mStrProd, mStrSer, mStrIface };
  if (mReady) return;
  if (EFI_ERROR (gBS->LocateProtocol (&mUsbGuid, NULL, (VOID **)&mUsb))) { mUsb = NULL; return; }
  if (!EFI_ERROR (gBS->CreateEventEx (EVT_NOTIFY_SIGNAL, TPL_CALLBACK, UsbDummyNotify, NULL, &mUsbInitGuid, &InitEvent))) {
    gBS->SignalEvent (InitEvent);
    gBS->CloseEvent (InitEvent);
  }
  ZeroMem (&Set, sizeof (Set));
  Set.DeviceDescriptor = mDevDesc;
  Set.Descriptors = &Cfg;
  Set.SSDeviceDescriptor = mSSDevDesc;
  Set.SSDescriptors = &SSCfg;
  Set.DeviceQualifier = mQualifier;
  Set.Bos = mBos;
  Set.StringCount = 5;
  Set.Strings = Strings;
  {
    EFI_STATUS Status = mUsb->StartEx (&Set);
    if (EFI_ERROR (Status)) {
      UniXNULog ("usb: StartEx failed %lx", (UINTN)Status);
      return;
    }
  }
  if (EFI_ERROR (mUsb->AllocateTransferBuffer (4096, (VOID **)&mRx))) return;
  if (EFI_ERROR (mUsb->AllocateTransferBuffer (4096, (VOID **)&mTx))) return;
  mConnected = TRUE;
  /* Make any kernel-initiated reset return to LK fastboot instead of Android. */
  UniXNUWriteFastbootReason ();
  /* Give the host time to SET_CONFIGURATION before the first OUT is submitted;
   * the USB device protocol does not always deliver an initial state event. */
  gBS->Stall (1000000);
  UniXNUUsbReadCrashRing ();
  mReady = TRUE;
  UniXNULog ("usb: UEFI fastboot/log server started");
}

BOOLEAN
UniXNUUsbCrashPending (VOID)
{
  return mCrashPending;
}

BOOLEAN
UniXNUUsbBootRequested (VOID)
{
  return mBootRequested;
}
