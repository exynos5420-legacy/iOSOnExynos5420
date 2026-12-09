/* HTC HD2 integration/publication changes: Garysss123, 2026-10-04. Original license notices are preserved. */
#if defined(BOARD_CONFIG_QSD8250_LEO) || defined(BOARD_CONFIG_S5L8740_N31)
/* Real Type2A controller reports through the original iOS7 IOHIDLib queue.
 * PL050, synthetic contacts, buttons and userland routing helpers are absent. */
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#ifdef enqueue
#undef enqueue
#endif
#include <IOKit/IOSharedDataQueue.h>
#include <IOKit/IODataQueueShared.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOInterruptEventSource.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include "IOS7LeoTouchTransport.h"
#include "IOS7LeoTouchWire.h"
#include "IOS7LeoTouchObservation.h"
#include "IOS7LeoTouchQueueProtocol.h"
extern "C" {
#include <mach/mach_time.h>
#include <mach/thread_policy.h>
#include <pexpert/pexpert.h>
extern kern_return_t thread_policy_set(thread_t thread, thread_policy_flavor_t flavor, thread_policy_t policy_info, mach_msg_type_number_t count);
extern int proc_selfpid(void);
#if defined(BOARD_CONFIG_S5L8740_N31)
extern int n31_pmu_poll_button(uint16_t *usage_page, uint16_t *usage, uint32_t *down);
extern int n31_mikey_poll_button(uint16_t *page, uint16_t *usage, uint32_t *down);
extern int n31_accel_read_xyz(int32_t *out_x_16_16, int32_t *out_y_16_16, int32_t *out_z_16_16);
struct N31InjTouch { uint16_t x, y; uint32_t down; };
static volatile struct N31InjTouch gN31InjRing[32];
static volatile uint32_t gN31InjHead = 0, gN31InjTail = 0;
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
volatile uint32_t exy_hid_dbg[16] __attribute__((aligned(64)));
/* Event-driven HID (no timer): producers (touch EINT thread, key EINT ring) kick the HID work loop.
 * IOInterruptEventSource::interruptOccurred is safe from any context. */
static IOInterruptEventSource *gExyHidSrc;
extern "C" void exy_hid_kick(void)
{
    IOInterruptEventSource *s = gExyHidSrc;
    if (s) s->interruptOccurred(0, 0, 0);
}
#endif
void n31_touch_inject(uint16_t x, uint16_t y, uint32_t down)
{
    uint32_t next = (gN31InjTail + 1u) & 31u;
    if (next == gN31InjHead) return;
    gN31InjRing[gN31InjTail].x = x;
    gN31InjRing[gN31InjTail].y = y;
    gN31InjRing[gN31InjTail].down = down ? 1u : 0u;
    __asm__ volatile("dsb sy" ::: "memory");
    gN31InjTail = next;
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
    exy_hid_kick();
#endif
}
#endif
}
#if defined(BOARD_CONFIG_S5L8740_N31)
/* 0 = iOS 7 (28B hdr, 88B dig, 24B key),
 * 1 = iOS 2/3/4.2 (24B hdr, 92B dig, 28B key, 32B accel),
 * 2 = iOS 4.3/5.1 (24B hdr, 96B dig +depth, 32B key +depth, 36B accel +depth),
 * 3 = iOS 6.1 (16B hdr, 104B dig, 40B key, 44B accel),
 * 4 = iOS 8+ (28B hdr, 92B dig +qualityRadiiAccuracy, 24B key, 40B accel). */
static int n31_hid_wire_mode(void)
{
 static int cached = -1;
 if (cached < 0) {
  int v = 0, ver = 0, hid43 = 0;
  bool has_ver = PE_parse_boot_argn("ios_ver", &ver, sizeof(ver));
  if (has_ver) {
   if (ver == 435 || ver == 43) {
    gN31DetectedIOSMajor = 4U;
    cached = 2;
   } else if (ver == 5) {
    gN31DetectedIOSMajor = 5U;
    cached = 2;
   } else if (ver == 6) {
    gN31DetectedIOSMajor = 6U;
    cached = 3;
   } else if (ver >= 2 && ver <= 4) {
    gN31DetectedIOSMajor = (uint32_t)ver;
    cached = 1;
   } else if (ver == 7) {
    gN31DetectedIOSMajor = 7U;
    cached = 0;
   } else if (ver == 8) {
    gN31DetectedIOSMajor = 8U;
    cached = 4;
   } else if (ver >= 9) {
    gN31DetectedIOSMajor = (uint32_t)ver;
    cached = 5;
   }
  }
  if (PE_parse_boot_argn("hid43", &hid43, sizeof(hid43)) && hid43 != 0) {
   cached = 2;
  }
  if (cached < 0) {
   cached = (PE_parse_boot_argn("ios4", &v, sizeof(v)) && v != 0) ? 1 : 0;
  }
  IOLog("IOS7LEO HID: wire_mode=%d (ios_major=%u)\n", cached, (unsigned)gN31DetectedIOSMajor);
 }
 return cached;
}
#endif
static volatile UInt32 leo_touch_observer_guard,leo_touch_observer_loss,leo_touch_observer_unknown;
static LeoTouchObservation leo_touch_observer_state;
static void leo_touch_observer_lost(void)
{
 for(unsigned n=0;n<4;n++){
  UInt32 old=leo_touch_observer_loss;if(old==UINT32_MAX)return;
  if(OSCompareAndSwap(old,old+1U,&leo_touch_observer_loss))return;
 }
 (void)OSCompareAndSwap(0,1,&leo_touch_observer_unknown);
}
extern "C" uint32_t ios7leo_touch_observe(LeoTouchObservation *out)
{
 if(!out || out->version!=IOS7_LEO_TOUCH_OBSERVATION_VERSION)return 0;
 if(!OSCompareAndSwap(0,1,&leo_touch_observer_guard)){leo_touch_observer_lost();return 0;}
 *out=leo_touch_observer_state;out->version=IOS7_LEO_TOUCH_OBSERVATION_VERSION;
 out->loss=leo_touch_observer_unknown?UINT32_MAX:leo_touch_observer_loss;
 OSMemoryBarrier();leo_touch_observer_guard=0;return out->known?1U:0U;
}
static void leo_touch_inc(unsigned *value) {if(*value!=UINT32_MAX)++*value;}
/* HD2 is ARMv7. Keep the compiler clobber explicit rather than depending on
 * the legacy OSAtomic.h _ARM_ARCH_7 selection and its older CP15 variant. */
static void leo_touch_queue_barrier(void *) {__asm__ volatile("dmb sy" ::: "memory");}
static void leo_touch_queue_copy(void *,void *destination,const void *source,uint32_t bytes)
{memcpy(destination,source,bytes);}

class IOS7LeoHIDQueue : public IOSharedDataQueue {
 OSDeclareDefaultStructors(IOS7LeoHIDQueue)
 unsigned notifyCalls,notifyOK,notifyBusy,notifyErrors,notifyNoPort,lastNotifyResult,lastNotifyTail,lastEnqueueFlags;
 bool lastNotifyValid;
public:
 virtual Boolean initWithCapacity(UInt32 size) {
  notifyCalls=notifyOK=notifyBusy=notifyErrors=notifyNoPort=lastNotifyTail=lastEnqueueFlags=0;
  lastNotifyResult=UINT32_MAX;lastNotifyValid=false;return IOSharedDataQueue::initWithCapacity(size);
 }
 UInt32 readerHead(void) const {return dataQueue?dataQueue->head:0;}
 UInt32 writerTail(void) const {return dataQueue?dataQueue->tail:0;}
 UInt32 enqueueNotificationFlags(void) const {return lastEnqueueFlags;}
 bool portPresent(void) const {return notifyMsg && ((mach_msg_header_t *)notifyMsg)->msgh_remote_port!=MACH_PORT_NULL;}
 bool sane(void) const {
  return dataQueue && dataQueue->queueSize==4096 &&
   dataQueue->head<=4096 && dataQueue->tail<=4096 &&
   !(dataQueue->head&3U) && !(dataQueue->tail&3U);
 }
 /* Only while the exclusive consumer is opening/closing under service lock. */
 void discardAll(void) {if(dataQueue){dataQueue->head=dataQueue->tail=0;OSMemoryBarrier();}}
 virtual Boolean enqueue(void *data,UInt32 bytes) {
  lastEnqueueFlags=0;if(!dataQueue)return false;
  LeoTouchQueueHooks hooks={0,leo_touch_queue_barrier,leo_touch_queue_copy};
  uint32_t flags=0;
  if(!leo_touch_queue_enqueue(&dataQueue->head,&dataQueue->tail,dataQueue->queueSize,
   (unsigned char *)dataQueue->queue,data,bytes,&hooks,&flags))return false;
  lastEnqueueFlags=flags;
  if(flags&LEO_TOUCH_UP_NOTIFY_SELECTED)sendDataAvailableNotification();
  return true;
 }
 virtual void sendDataAvailableNotification(void) {
  leo_touch_inc(&notifyCalls);lastNotifyTail=writerTail();lastNotifyResult=UINT32_MAX;lastNotifyValid=false;
  mach_msg_header_t *message=(mach_msg_header_t *)notifyMsg;
  if(!message || !message->msgh_remote_port){leo_touch_inc(&notifyNoPort);return;}
  lastEnqueueFlags|=LEO_TOUCH_UP_NOTIFY_PORT;
  kern_return_t result=mach_msg_send_from_kernel_proper(message,message->msgh_size);
  lastNotifyResult=(UInt32)result;lastNotifyValid=true;
  if(result==MACH_MSG_SUCCESS){leo_touch_inc(&notifyOK);lastEnqueueFlags|=LEO_TOUCH_UP_NOTIFY_OK;}
  else if(result==MACH_SEND_TIMED_OUT){leo_touch_inc(&notifyBusy);lastEnqueueFlags|=LEO_TOUCH_UP_NOTIFY_BUSY;}
  else{leo_touch_inc(&notifyErrors);lastEnqueueFlags|=LEO_TOUCH_UP_NOTIFY_ERROR;}
 }
 void snapshot(LeoTouchObservation *out) const {
  out->notify_calls=notifyCalls;out->notify_ok=notifyOK;out->notify_busy=notifyBusy;
  out->notify_errors=notifyErrors;out->notify_no_port=notifyNoPort;
  out->last_notify_result=lastNotifyResult;out->last_notify_tail=lastNotifyTail;
  if(portPresent())out->observation_flags|=LEO_TOUCH_OBS_PORT_PRESENT;
  if(lastNotifyValid)out->observation_flags|=LEO_TOUCH_OBS_NOTIFY_RESULT_VALID;
  if(notifyCalls==UINT32_MAX || notifyOK==UINT32_MAX || notifyBusy==UINT32_MAX ||
   notifyErrors==UINT32_MAX || notifyNoPort==UINT32_MAX)out->observation_flags|=LEO_TOUCH_OBS_COUNTER_SATURATED;
 }
};
class IOS7LeoHIDTouchClient;
/* Matching class name is the original userspace IOServiceMatching contract. */
class IOHIDEventService : public IOService {
 OSDeclareDefaultStructors(IOHIDEventService)
 IOMemoryDescriptor *device[LEO_TOUCH_REGIONS],*queueMemory;
 IOMemoryMap *mapping[LEO_TOUCH_REGIONS];
 volatile uint8_t *registers[LEO_TOUCH_REGIONS];
 IOLock *lock;
 IOWorkLoop *loop;
 IOTimerEventSource *timer;
 IOS7LeoHIDQueue *queue;
 IOS7LeoHIDTouchClient *consumer;
 LeoTouchState state;
 LeoHIDPacket pendingPacket,lastPacket;
 bool opened,pending,previousDown,lastValid;
 unsigned packetLogs,eventLogs,queueErrors,transferLogs,readerProgress,readerLogs,observedHead;
 unsigned initValid,published,clientPID,mapCalls,notificationCalls,enqueued,downEvents,moveEvents,upEvents,queueFailures;
 unsigned queueEpoch,lastUpEpoch,lastUpEnqueued,lastUpTail,lastUpSequence,lastUpX,lastUpY,lastUpNotifyFlags;
 uint64_t lastUpTimestamp,serviceSender;
#if defined(BOARD_CONFIG_S5L8740_N31)
 uint64_t lastContactNs;
 uint16_t lastContactX,lastContactY;
 uint8_t lastFingerID;
 bool accelMode;
 bool accelExplicitRate;
 uint32_t accelIntervalUs;
 uint64_t accelLastNs;
 int32_t accelLastX, accelLastY, accelLastZ;
 unsigned accelEvents;
#endif
 int initResult;
 static uint32_t readRegister(void *,uint32_t,uint32_t);
 static void writeRegister(void *,uint32_t,uint32_t,uint32_t);
 static uint64_t nowNanoseconds(void *);
 static int delayMicroseconds(void *,uint32_t);
 static void tick(OSObject *,IOTimerEventSource *);
 void poll(void);
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
 IOInterruptEventSource *evsrc;
 static void kicked(OSObject *, IOInterruptEventSource *, int);
#endif
 bool publishProperties(void);
 void commitPacket(void);
 void closeReader(void);
 void publishSnapshot(void);
public:
 virtual bool init(OSDictionary *dictionary=0);
 virtual bool start(IOService *provider);
 virtual void free(void);
 virtual IOReturn newUserClient(task_t,void *,UInt32,OSDictionary *,IOUserClient **);
#if defined(BOARD_CONFIG_S5L8740_N31)
 virtual IOReturn setProperties(OSObject *properties);
 void setAccelMode(bool on) { accelMode = on; }
#endif
 bool claim(IOS7LeoHIDTouchClient *);
 void unclaim(IOS7LeoHIDTouchClient *);
 IOReturn method(uint32_t,IOExternalMethodArguments *);
 IOReturn setPort(IOS7LeoHIDTouchClient *,mach_port_t,UInt32);
 IOReturn mapQueue(UInt32,IOOptionBits *,IOMemoryDescriptor **);
 void notePublished(void);
};
class IOS7LeoHIDTouchClient : public IOUserClient {
 OSDeclareDefaultStructors(IOS7LeoHIDTouchClient)
 IOHIDEventService *service;
 mach_port_t notification;
 IOLock *clientLock;
public:
 virtual bool initWithTask(task_t,void *,UInt32,OSDictionary *);
 virtual bool start(IOService *);
 virtual void free(void);
 virtual IOReturn clientClose(void);
 virtual IOService *getService(void);
 /* Both original ABI slots exist in this XNU. MIG dispatch uses the64-bit slot. */
 virtual IOReturn registerNotificationPort(mach_port_t,UInt32,io_user_reference_t);
 virtual IOReturn registerNotificationPort(mach_port_t,UInt32,UInt32);
 virtual IOReturn clientMemoryForType(UInt32,IOOptionBits *,IOMemoryDescriptor **);
 virtual IOReturn externalMethod(uint32_t,IOExternalMethodArguments *,
  IOExternalMethodDispatch *,OSObject *,void *);
};
OSDefineMetaClassAndStructors(IOS7LeoHIDQueue,IOSharedDataQueue)
OSDefineMetaClassAndStructors(IOHIDEventService,IOService)
OSDefineMetaClassAndStructors(IOS7LeoHIDTouchClient,IOUserClient)

bool IOHIDEventService::init(OSDictionary *dictionary)
{
 if(!IOService::init(dictionary))return false;
 bzero(device,sizeof(device));bzero(mapping,sizeof(mapping));bzero(registers,sizeof(registers));
 queueMemory=0;lock=0;loop=0;timer=0;queue=0;consumer=0;
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
 evsrc=NULL;
#endif
 bzero(&state,sizeof(state));bzero(&pendingPacket,sizeof(pendingPacket));bzero(&lastPacket,sizeof(lastPacket));
 opened=pending=previousDown=lastValid=false;
 packetLogs=eventLogs=queueErrors=transferLogs=readerProgress=readerLogs=observedHead=0;
 initValid=published=clientPID=mapCalls=notificationCalls=enqueued=downEvents=moveEvents=upEvents=queueFailures=0;
 queueEpoch=lastUpEpoch=lastUpEnqueued=lastUpTail=lastUpSequence=lastUpX=lastUpY=lastUpNotifyFlags=0;
 /* IORegistryEntry assigns its ID on attachToParent, after init. */
 lastUpTimestamp=0;serviceSender=0;
#if defined(BOARD_CONFIG_S5L8740_N31)
 lastContactNs=0;lastContactX=0;lastContactY=0;lastFingerID=0;
 accelMode=false;accelExplicitRate=false;accelIntervalUs=100000U;accelLastNs=0;accelLastX=0;accelLastY=0;accelLastZ=0;accelEvents=0;
#endif
 initResult=LEO_TOUCH_NOT_READY;
 return true;
}
void IOHIDEventService::publishSnapshot(void)
{
#if defined(BOARD_CONFIG_S5L8740_N31)
 if(accelMode)return;
#endif
 if(!OSCompareAndSwap(0,1,&leo_touch_observer_guard)){leo_touch_observer_lost();return;}
 serviceSender=getRegistryEntryID();
 LeoTouchObservation v={};v.version=IOS7_LEO_TOUCH_OBSERVATION_VERSION;v.known=1;
 v.init_valid=initValid;v.init_ready=state.ready;v.init_result=initResult;
 v.init_stage=state.stage;v.id_word=state.id_word;v.published=published;
 v.client_pid=clientPID;v.opened=opened;v.map_calls=mapCalls;v.notification_calls=notificationCalls;
 v.real_reports=state.packets;v.enqueued=enqueued;v.down_events=downEvents;v.move_events=moveEvents;v.up_events=upEvents;
 v.queue_failures=queueFailures;v.reader_progress=readerProgress;
 v.reader_head=queue?queue->readerHead():0;v.writer_tail=queue?queue->writerTail():0;v.pending=pending;
 v.last_sequence=state.sequence;v.last_x=state.last_x;v.last_y=state.last_y;v.last_down=(state.last_contacts!=0);
 v.transport_errors=state.errors;
 v.queue_epoch=queueEpoch;v.last_up_epoch=lastUpEpoch;v.last_up_enqueued=lastUpEnqueued;
 v.last_up_tail=lastUpTail;v.last_up_sequence=lastUpSequence;v.last_up_x=lastUpX;v.last_up_y=lastUpY;
 v.last_up_notify_flags=lastUpNotifyFlags;v.last_up_timestamp=lastUpTimestamp;v.service_sender=serviceSender;
 v.last_notify_result=UINT32_MAX;if(queue)queue->snapshot(&v);
 if(queueEpoch==UINT32_MAX || enqueued==UINT32_MAX || downEvents==UINT32_MAX || moveEvents==UINT32_MAX ||
  upEvents==UINT32_MAX || queueFailures==UINT32_MAX || readerProgress==UINT32_MAX || mapCalls==UINT32_MAX ||
  notificationCalls==UINT32_MAX || state.packets==UINT32_MAX || state.sequence==UINT32_MAX || state.errors==UINT32_MAX)
  v.observation_flags|=LEO_TOUCH_OBS_COUNTER_SATURATED;
 leo_touch_observer_state=v;
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
 /* cpu1mon mirror (mon.py sym exy_hid_dbg 64): 'HIDS', opened, pid, map, notif, enqueued, down, move, up,
  * qfail, rhead, wtail, pending */
 {
  exy_hid_dbg[0]=0x53444948u;exy_hid_dbg[1]=opened;exy_hid_dbg[2]=clientPID;exy_hid_dbg[3]=mapCalls;
  exy_hid_dbg[4]=notificationCalls;exy_hid_dbg[5]=enqueued;exy_hid_dbg[6]=downEvents;exy_hid_dbg[7]=moveEvents;
  exy_hid_dbg[8]=upEvents;exy_hid_dbg[9]=queueFailures;exy_hid_dbg[10]=v.reader_head;exy_hid_dbg[11]=v.writer_tail;
  exy_hid_dbg[12]=pending;
 }
#endif
 OSMemoryBarrier();leo_touch_observer_guard=0;
}
void IOHIDEventService::notePublished(void)
{
 IOLockLock(lock);published=1;publishSnapshot();IOLockUnlock(lock);
}
uint32_t IOHIDEventService::readRegister(void *cookie,uint32_t region,uint32_t offset)
{
 IOHIDEventService *s=(IOHIDEventService *)cookie;
 if(!s || region>=LEO_TOUCH_REGIONS || offset>=4096 || (offset&3U) || !s->registers[region])return UINT32_MAX;
 __asm__ volatile("dsb sy" ::: "memory");
 uint32_t value=*(volatile uint32_t *)(s->registers[region]+offset);
 __asm__ volatile("dsb sy" ::: "memory");return value;
}
void IOHIDEventService::writeRegister(void *cookie,uint32_t region,uint32_t offset,uint32_t value)
{
 IOHIDEventService *s=(IOHIDEventService *)cookie;
 if(!s || region>=LEO_TOUCH_REGIONS || offset>=4096 || (offset&3U) || !s->registers[region])return;
 *(volatile uint32_t *)(s->registers[region]+offset)=value;
 __asm__ volatile("dsb sy" ::: "memory");
}
uint64_t IOHIDEventService::nowNanoseconds(void *)
{
 uint64_t now=0;(absolutetime_to_nanoseconds)(mach_absolute_time(),&now);return now;
}
int IOHIDEventService::delayMicroseconds(void *,uint32_t microseconds)
{
 if(microseconds>1000U)IOSleep(microseconds/1000U+(microseconds%1000U!=0));
 else IODelay(microseconds);
 return 1;
}
bool IOHIDEventService::publishProperties(void)
{
#if defined(BOARD_CONFIG_S5L8740_N31)
 if(accelMode){
  setName("N31LIS3DHAccelerometer");setProperty("HIDServiceSupport",true);
  setProperty("PrimaryUsagePage",0xff00U,32);setProperty("PrimaryUsage",3U,32);
  setProperty("Built-In",true);setProperty("Transport","I2C");
  setProperty("Product","N31 LIS3DH Accelerometer");
  setProperty("Manufacturer","STMicroelectronics");
  setProperty("VendorID",(unsigned long long)0,32);setProperty("ProductID",2,32);
  setProperty("ReportInterval",(unsigned long long)accelIntervalUs,32);
  setProperty("QueueSize",4096,32);
  OSDictionary *pair=OSDictionary::withCapacity(2);OSArray *pairs=OSArray::withCapacity(1);
  OSNumber *page=OSNumber::withNumber(0xff00U,32),*usage=OSNumber::withNumber(3U,32);
  if(!pair || !pairs || !page || !usage){if(pair)pair->release();if(pairs)pairs->release();if(page)page->release();if(usage)usage->release();return false;}
  pair->setObject("DeviceUsagePage",page);pair->setObject("DeviceUsage",usage);
  pairs->setObject(pair);page->release();usage->release();pair->release();
  setProperty("DeviceUsagePairs",pairs);pairs->release();
  OSDictionary *plugins=OSDictionary::withCapacity(4);
  OSString *path=OSString::withCString("IOHIDFamily.kext/PlugIns/IOHIDLib.plugin");
  if(!plugins || !path){if(plugins)plugins->release();if(path)path->release();return false;}
  plugins->setObject("7DDEECA8-A7B4-11DA-8A0E-0014519758EF",path);
  plugins->setObject("FA12FA38-6F1A-11D4-BA0C-0005028F18D5",path);
  plugins->setObject("0516B563-B15B-11DA-96EB-0014519758EF",path);
  plugins->setObject("40A57A4E-26A0-11D8-9295-000A958A2C78",path);
  setProperty("IOCFPlugInTypes",plugins);path->release();plugins->release();return true;
 }
#endif
 setName("IOS7LeoType2ATouch");setProperty("HIDServiceSupport",true);
 setProperty("IOS7LabBackend","HTC Leo physical Type2A I2C native HID queue");
 setProperty("PrimaryUsagePage",13,32);setProperty("PrimaryUsage",4,32);
 setProperty("Built-In",true);setProperty("DisplayIntegrated",true);
 setProperty("Transport","I2C");setProperty("Product","HTC Leo Type2A touch");
 setProperty("Manufacturer","HD2 legacy lab");setProperty("VendorID",(unsigned long long)0,32);
 setProperty("ProductID",1,32);setProperty("ReportInterval",8000,32);setProperty("QueueSize",4096,32);
 OSDictionary *pair=OSDictionary::withCapacity(2);OSArray *pairs=OSArray::withCapacity(2);
 OSNumber *page=OSNumber::withNumber(13,32),*usage=OSNumber::withNumber(4,32);
 if(!pair || !pairs || !page || !usage){if(pair)pair->release();if(pairs)pairs->release();if(page)page->release();if(usage)usage->release();return false;}
 pair->setObject("DeviceUsagePage",page);pair->setObject("DeviceUsage",usage);
 pairs->setObject(pair);
 page->release();usage->release();pair->release();
#if defined(BOARD_CONFIG_S5L8740_N31)
 {
  OSDictionary *bpair=OSDictionary::withCapacity(2);
  OSNumber *bpage=OSNumber::withNumber(12,32),*busage=OSNumber::withNumber(1,32);
  if(bpair && bpage && busage){
   bpair->setObject("DeviceUsagePage",bpage);bpair->setObject("DeviceUsage",busage);
   pairs->setObject(bpair);
  }
  if(bpage)bpage->release();if(busage)busage->release();if(bpair)bpair->release();
 }
#endif
 setProperty("DeviceUsagePairs",pairs);pairs->release();
 OSDictionary *plugins=OSDictionary::withCapacity(4);
 OSString *path=OSString::withCString("IOHIDFamily.kext/PlugIns/IOHIDLib.plugin");
 if(!plugins || !path){if(plugins)plugins->release();if(path)path->release();return false;}
 plugins->setObject("7DDEECA8-A7B4-11DA-8A0E-0014519758EF",path);
 plugins->setObject("FA12FA38-6F1A-11D4-BA0C-0005028F18D5",path);
 plugins->setObject("0516B563-B15B-11DA-96EB-0014519758EF",path);
 plugins->setObject("40A57A4E-26A0-11D8-9295-000A958A2C78",path);
 setProperty("IOCFPlugInTypes",plugins);path->release();plugins->release();return true;
}
bool IOHIDEventService::start(IOService *provider)
{
 if(!IOService::start(provider))return false;
 lock=IOLockAlloc();queue=new IOS7LeoHIDQueue;
 if(!lock || !queue || !queue->initWithCapacity(4096))return false;
 queueMemory=queue->getMemoryDescriptor();if(!queueMemory)return false;
#if defined(BOARD_CONFIG_S5L8740_N31)
 if(accelMode){
  loop=IOWorkLoop::workLoop();timer=IOTimerEventSource::timerEventSource(this,tick);
  if(!loop || !timer || loop->addEventSource(timer)!=kIOReturnSuccess)return false;
  if(!publishProperties())return false;
  if(timer->setTimeoutMS(20)!=kIOReturnSuccess)return false;
  IOLog("N31AccelHID: published IOHIDEventService usage=0xff00/0x0003 (LIS3DH)\n");
  return true;
 }
#endif
#if defined(BOARD_CONFIG_S5L8740_N31)
 static const uint32_t physical[LEO_TOUCH_REGIONS]={0x3d200000U,0x3c500000U,0x3cf00000U,0x39700000U};
#else
 static const uint32_t physical[LEO_TOUCH_REGIONS]={0xa9900000U,0xa8600000U,0xa9000000U,0xa9100000U};
#endif
 for(unsigned n=0;n<LEO_TOUCH_REGIONS;n++){
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
  /* chagallte: the touch controller lives in pexpert (pe_exynos5420_touch.c, n31_touch_inject); the nano
   * register addresses are kernel RAM here, so map nothing. */
  (void)physical;registers[n]=0;continue;
#endif
  device[n]=IOMemoryDescriptor::withPhysicalAddress(physical[n],4096,kIODirectionInOut);
  mapping[n]=device[n]?device[n]->map(kIOMapInhibitCache):0;
  if(!mapping[n] || !mapping[n]->getAddress()){
   IOLog("IOS7LEO TOUCH mapping-failed region=%u; no service published\n",n);return false;
  }
  registers[n]=(volatile uint8_t *)mapping[n]->getAddress();
 }
 LeoTouchIO io={this,readRegister,writeRegister,nowNanoseconds,delayMicroseconds,4096};
 int result=leo_touch_transport_init(&state,&io);
 initValid=1;initResult=result;publishSnapshot();
 IOLog("IOS7LEO TOUCH init result=%d stage=%u id=%08x diagnostic=%08x status=%08x actual-controller-only\n",
  result,state.stage,state.id_word,state.last_diagnostic,state.last_status);
 if(result!=LEO_TOUCH_OK || !state.ready)return false;
 loop=IOWorkLoop::workLoop();timer=IOTimerEventSource::timerEventSource(this,tick);
 if(!loop || !timer || loop->addEventSource(timer)!=kIOReturnSuccess)return false;
 if(!publishProperties())return false;
#if defined(BOARD_CONFIG_S5L8740_N31)
 if(!accelMode && loop->getThread()){
  /* Promote SPI2 touch polling to RT Time-Constraint policy (tight 1.0ms
   * constraint) so finger samples arrive at a steady 200 Hz even during heavy
   * SpringBoard RenderServer animations without any preemption jitter.
   * Never promote accelMode to RT — accelerometer polling must not preempt UI! */
  AbsoluteTime p_abs, c_abs, x_abs;
  nanoseconds_to_absolutetime(5000000ULL, &p_abs);
  nanoseconds_to_absolutetime(300000ULL, &c_abs);
  nanoseconds_to_absolutetime(1000000ULL, &x_abs);
  uint64_t p64 = 0, c64 = 0, x64 = 0;
  memcpy(&p64, &p_abs, sizeof(p64));
  memcpy(&c64, &c_abs, sizeof(c64));
  memcpy(&x64, &x_abs, sizeof(x64));
  thread_time_constraint_policy_data_t trt = {
   (uint32_t)p64, (uint32_t)c64, (uint32_t)x64, TRUE
  };
  (void)thread_policy_set(loop->getThread(), THREAD_TIME_CONSTRAINT_POLICY,
                          (thread_policy_t)&trt, THREAD_TIME_CONSTRAINT_POLICY_COUNT);
 }
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
 /* chagallte: no periodic poll. The work loop runs poll() when a producer kicks it (exy_hid_kick);
  * the timer is only a one-shot retry while the client's queue is full. */
 evsrc = IOInterruptEventSource::interruptEventSource(this, kicked);
 if (!evsrc || loop->addEventSource(evsrc) != kIOReturnSuccess) return false;
 gExyHidSrc = evsrc;
 exy_hid_kick();                 /* drain anything queued before start */
#else
 if(timer->setTimeoutMS(8)!=kIOReturnSuccess)return false;
#endif
#else
 if(timer->setTimeoutMS(10)!=kIOReturnSuccess)return false;
#endif
#if defined(BOARD_CONFIG_S5L8740_N31)
 IOLog("IOS7LEO TOUCH service-ready usage13/4 physical240x432 native204B queue4096; SPI2\n");
#else
 IOLog("IOS7LEO TOUCH service-ready usage13/4 physical480x800 native204B queue4096; not-gesture-proof\n");
#endif
 return true;
}
void IOHIDEventService::free(void)
{
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
 if(evsrc){ if(gExyHidSrc==evsrc)gExyHidSrc=NULL; if(loop)loop->removeEventSource(evsrc); evsrc->release(); }
#endif
 if(timer)timer->cancelTimeout();if(loop && timer)loop->removeEventSource(timer);
 if(timer)timer->release();if(loop)loop->release();
 if(queueMemory)queueMemory->release();if(queue)queue->release();
 for(unsigned n=0;n<LEO_TOUCH_REGIONS;n++){
  if(mapping[n])mapping[n]->release();if(device[n])device[n]->release();
 }
 if(lock)IOLockFree(lock);IOService::free();
}
#if defined(BOARD_CONFIG_S5L8740_N31)
extern "C" int n31_display_is_on(void);
extern "C" int n31_is_real_hw(void);
extern "C" void n31_activity_kick(void);
static uint64_t gN31LastTouchActivityNs = 0;
static bool gN31LastContactInjected = false;
#endif

void IOHIDEventService::tick(OSObject *owner,IOTimerEventSource *source)
{
 IOHIDEventService *service=OSDynamicCast(IOHIDEventService,owner);
 if(service)service->poll();
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
 if (service && !service->accelMode) {
  if (service->pending) source->setTimeoutMS(8);   /* client queue was full: retry */
  return;
 }
#endif
#if defined(BOARD_CONFIG_S5L8740_N31)
 int disp_on = n31_display_is_on();
 UInt32 nextMs;
 if (service && service->accelMode) {
  if (!disp_on || !service->opened || service->accelIntervalUs == 0U) nextMs = disp_on ? 200U : 500U;
  else {
   nextMs = service->accelIntervalUs / 1000U;
   if (nextMs < 20U) nextMs = 20U;
   if (nextMs > 200U) nextMs = 200U;
  }
 } else if (!disp_on) {
  /* Screen OFF/locked: pause SPI2 touch polling; keep crisp 20 ms PMU/remote button check */
  nextMs = 20U;
 } else if (service && service->previousDown) {
  nextMs = 5U; /* 200 Hz buttery drag/scroll while touching */
 } else {
  uint64_t now = mach_absolute_time();
  nextMs = (gN31LastTouchActivityNs && (now - gN31LastTouchActivityNs) < 1500000000ULL) ? 8U : 16U;
 }
 IOReturn result=source->setTimeoutMS(nextMs);
#else
 IOReturn result=source->setTimeoutMS(10);
#endif
 static unsigned logs;if(result!=kIOReturnSuccess && logs<1U){++logs;IOLog("IOS7LEO TOUCH rearm-error=%x; no further polling claimed\n",result);}
}
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
void IOHIDEventService::kicked(OSObject *owner, IOInterruptEventSource *, int)
{
 IOHIDEventService *service = OSDynamicCast(IOHIDEventService, owner);
 if (!service) return;
 service->poll();
 if (service->pending && service->timer) service->timer->setTimeoutMS(8);
}
#endif
void IOHIDEventService::commitPacket(void)
{
 bool down=(pendingPacket.finger.options&0x20000U)!=0;
 leo_touch_inc(&enqueued);if(down)leo_touch_inc(previousDown?&moveEvents:&downEvents);else leo_touch_inc(&upEvents);
 if(!down){
  lastUpEpoch=queueEpoch;lastUpEnqueued=enqueued;lastUpTail=queue->writerTail();
  lastUpSequence=state.sequence;lastUpX=state.last_x;lastUpY=state.last_y;
  lastUpTimestamp=pendingPacket.header.timeStamp;lastUpNotifyFlags=queue->enqueueNotificationFlags();
 }
 if(eventLogs<32U){
  ++eventLogs;
  IOLog("IOS7LEO TOUCH enqueued seq=%u kind=%s x=%u y=%u down=%u timestamp=%llu; queue-enqueue-not-UI-consumption\n",
   state.sequence,down?(previousDown?"move":"down"):"up",(unsigned)state.last_x,(unsigned)state.last_y,
   (unsigned)down,(unsigned long long)pendingPacket.header.timeStamp);
 }
 previousDown=down;lastPacket=pendingPacket;lastValid=true;pending=false;
 publishSnapshot();
}
#if defined(BOARD_CONFIG_S5L8740_N31)
static bool n31_enqueue_touch_packet(IOS7LeoHIDQueue *queue, const LeoHIDPacket *pkt)
{
 if (!queue || !pkt || !queue->sane()) return false;
 int wmode = n31_hid_wire_mode();
 if (wmode == 5) {
  N31IOS9HIDTouchPacket p9;
  n31_convert_touch_to_ios9(pkt, &p9);
  return queue->enqueue(&p9, sizeof(p9));
 } else if (wmode == 4) {
  N31IOS8HIDTouchPacket p8;
  n31_convert_touch_to_ios8(pkt, &p8);
  return queue->enqueue(&p8, sizeof(p8));
 } else if (wmode == 3) {
  N31IOS6HIDTouchPacket p6;
  n31_convert_touch_to_ios6(pkt, &p6);
  return queue->enqueue(&p6, sizeof(p6));
 } else if (wmode == 2) {
  N31IOS43HIDTouchPacket p43;
  n31_convert_touch_to_ios43(pkt, &p43);
  return queue->enqueue(&p43, sizeof(p43));
 } else if (wmode == 1) {
  N31IOS2HIDTouchPacket p4;
  size_t p4sz = n31_convert_touch_to_ios4_ex(pkt, &p4);
  return queue->enqueue(&p4, p4sz);
 }
 return queue->enqueue((void *)pkt, sizeof(*pkt));
}
#endif

void IOHIDEventService::poll(void)
{
 IOLockLock(lock);
#if defined(BOARD_CONFIG_S5L8740_N31)
 if(accelMode){
  if(opened && accelIntervalUs > 0U && n31_display_is_on()){
   uint64_t now = mach_absolute_time();
   uint64_t intervalNs = (uint64_t)accelIntervalUs * 1000ULL;
   if(now - accelLastNs >= intervalNs){
    accelLastNs = now;
    int32_t ax=0, ay=0, az=0;
    if(n31_accel_read_xyz(&ax, &ay, &az)){
     int32_t dx = ax - accelLastX; if (dx < 0) dx = -dx;
     int32_t dy = ay - accelLastY; if (dy < 0) dy = -dy;
     int32_t dz = az - accelLastZ; if (dz < 0) dz = -dz;
     /* When no app explicitly requested streaming ReportInterval, suppress stationary
      * noise (<0.05g) so idle backboardd/syslogd stay at 0% CPU on real S5L8740! */
     if (!accelExplicitRate && accelEvents > 0U && dx < 3276 && dy < 3276 && dz < 3276) {
      IOLockUnlock(lock);
      return;
     }
     accelLastX = ax; accelLastY = ay; accelLastZ = az;
     bool aok = false;
     int wmode = n31_hid_wire_mode();
     if(wmode >= 4){
      N31IOS8HIDAccelPacket ap8;
      aok = n31_make_ios8_accel_packet(ax, ay, az, now, getRegistryEntryID(), &ap8) &&
            queue->sane() && queue->enqueue(&ap8, sizeof(ap8));
     }else if(wmode == 3){
      N31IOS6HIDAccelPacket ap6;
      aok = n31_make_ios6_accel_packet(ax, ay, az, now, &ap6) &&
            queue->sane() && queue->enqueue(&ap6, sizeof(ap6));
     }else if(wmode == 2){
      N31IOS43HIDAccelPacket ap43;
      aok = n31_make_ios43_accel_packet(ax, ay, az, now, getRegistryEntryID(), &ap43) &&
            queue->sane() && queue->enqueue(&ap43, sizeof(ap43));
     }else{
      N31IOS4HIDAccelPacket ap;
      aok = n31_make_ios4_accel_packet(ax, ay, az, now, getRegistryEntryID(), &ap) &&
            queue->sane() && queue->enqueue(&ap, sizeof(ap));
     }
     if(aok){
      ++accelEvents;
      if(accelEvents <= 4U){
       IOLog("N31AccelHID: enqueued #%u q16=(%d,%d,%d) interval=%uus\n",
             accelEvents, (int)ax, (int)ay, (int)az, (unsigned)accelIntervalUs);
      }
     }
    }
   }
  }
  IOLockUnlock(lock);
  return;
 }
#endif
 UInt32 head=queue->readerHead();
 if(head!=observedHead){
  leo_touch_inc(&readerProgress);
  if(readerLogs<8U){++readerLogs;IOLog("IOS7LEO TOUCH reader-head head=%u tail=%u; queue-progress-only\n",head,queue->writerTail());}
  observedHead=head;
 }
 /* Refresh actual shared RAM frontiers on every normal20ms poll, including
  * no new input/read errors. Observation never initiates hardware reads. */
 publishSnapshot();
 if(pending && opened){
  bool enq_ok=false;
#if defined(BOARD_CONFIG_S5L8740_N31)
  enq_ok = n31_enqueue_touch_packet(queue, &pendingPacket);
#else
  enq_ok=queue->sane() && queue->enqueue(&pendingPacket,sizeof(pendingPacket));
#endif
  if(!enq_ok){leo_touch_inc(&queueFailures);publishSnapshot();IOLockUnlock(lock);return;}
  commitPacket();
 }
#if defined(BOARD_CONFIG_S5L8740_N31)
 if(opened && !pending){
  uint16_t bpage=0,busage=0;uint32_t bdown=0;
  for(unsigned bn=0;bn<4 && (n31_pmu_poll_button(&bpage,&busage,&bdown) || n31_mikey_poll_button(&bpage,&busage,&bdown));bn++){
   bool ok=false;
   int wmode = n31_hid_wire_mode();
   if(wmode == 5 && gN31DetectedIOSMajor >= 10U){
    N31IOS10HIDButtonPacket bkt10;
    ok=n31_make_ios10_button_packet(bpage,busage,bdown,mach_absolute_time(),getRegistryEntryID(),&bkt10) &&
       queue->sane() && queue->enqueue(&bkt10,sizeof(bkt10));
   }else if(wmode == 3){
    N31IOS6HIDButtonPacket bkt6;
    ok=n31_make_ios6_button_packet(bpage,busage,bdown,mach_absolute_time(),&bkt6) &&
       queue->sane() && queue->enqueue(&bkt6,sizeof(bkt6));
   }else if(wmode == 2){
    N31IOS43HIDButtonPacket bkt43;
    ok=n31_make_ios43_button_packet(bpage,busage,bdown,mach_absolute_time(),getRegistryEntryID(),&bkt43) &&
       queue->sane() && queue->enqueue(&bkt43,sizeof(bkt43));
   }else if(wmode == 1){
    N31IOS4HIDButtonPacket bkt4;
    ok=n31_make_ios4_button_packet(bpage,busage,bdown,mach_absolute_time(),getRegistryEntryID(),&bkt4) &&
       queue->sane() && queue->enqueue(&bkt4,sizeof(bkt4));
   }else{
    N31HIDButtonPacket bkt;
    ok=n31_make_button_packet(bpage,busage,bdown,mach_absolute_time(),getRegistryEntryID(),&bkt) &&
       queue->sane() && queue->enqueue(&bkt,sizeof(bkt));
   }
   if(ok){
    IOLog("IOS7LEO BTN enqueued page=0x%x usage=0x%x down=%u\n",(unsigned)bpage,(unsigned)busage,(unsigned)bdown);
   }
  }
  if (!n31_display_is_on()) {
   gN31InjHead = gN31InjTail;
  }
  while (gN31InjHead != gN31InjTail && !pending) {
   uint16_t ix = gN31InjRing[gN31InjHead].x;
   uint16_t iy = gN31InjRing[gN31InjHead].y;
   uint32_t idown = gN31InjRing[gN31InjHead].down;
   gN31InjHead = (gN31InjHead + 1u) & 31u;
   if (leo_touch_make_hid_packet(ix, iy, idown, previousDown,
       mach_absolute_time(), getRegistryEntryID(), &pendingPacket)) {
    state.last_x = ix; state.last_y = iy; ++state.sequence;
    bool tok = n31_enqueue_touch_packet(queue, &pendingPacket);
    if (tok) {
     lastContactX = ix; lastContactY = iy;
     lastContactNs = idown ? mach_absolute_time() : 0;
     gN31LastContactInjected = idown ? true : false;
     commitPacket();
    } else {
     pending = true;
     break;
    }
   }
  }
 }
#endif
#if defined(BOARD_CONFIG_S5L8740_N31)
 if (!n31_display_is_on()) {
  if (opened && !pending && previousDown) {
   if (leo_touch_make_hid_packet(lastContactX, lastContactY, 0, true,
       mach_absolute_time(), getRegistryEntryID(), &pendingPacket)) {
    if (n31_enqueue_touch_packet(queue, &pendingPacket)) commitPacket();
   }
   lastContactNs = 0;
  }
  IOLockUnlock(lock);
  return;
 }
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
 IOLockUnlock(lock);
 return;
#endif
 for(unsigned drain=0;drain<4U;drain++){
  LeoTouchReport report;int result=leo_touch_transport_poll(&state,&report);
  if(result>0){
   gN31LastTouchActivityNs = mach_absolute_time();
   n31_activity_kick();
  }
  if(result<0){
   publishSnapshot();
   if(transferLogs<4U){++transferLogs;IOLog("IOS7LEO TOUCH poll-error=%d stage=%u status=%08x diagnostic=%08x; no-synthetic-up\n",result,state.stage,state.last_status,state.last_diagnostic);}
   break;
  }
  if(result==0){
   /* Real touch hardware streams continuously every 8-16 ms while a finger is down
    * and goes silent on lift; using a 52 ms lost-contact grace on real silicon avoids
    * synthetic touch-UP taps during brief Spotlight/FBO layout pauses while keeping
    * crisp flick velocity (1500 ms for USB-injected drags or NanoEmu motionless holds). */
   uint64_t lost_ns = (!gN31LastContactInjected && n31_is_real_hw()) ? 52000000ULL : 1500000000ULL;
   if(drain==0 && opened && !pending && previousDown && lastContactNs &&
      (mach_absolute_time()-lastContactNs)>=lost_ns){
    uint64_t up_ts = (!gN31LastContactInjected && n31_is_real_hw())
        ? (lastContactNs + 4000000ULL)
        : mach_absolute_time();
    if (lastValid && up_ts <= lastPacket.header.timeStamp + 1000000ULL)
        up_ts = lastPacket.header.timeStamp + 1000000ULL;
    if(leo_touch_make_hid_packet(lastContactX,lastContactY,0,true,
       up_ts,getRegistryEntryID(),&pendingPacket)){
     if(n31_enqueue_touch_packet(queue, &pendingPacket)) commitPacket();
    }
    state.last_contacts = 0;
    gN31LastContactInjected = false;
    lastContactNs=0;
   }
   break;
  }
  publishSnapshot();
  if(packetLogs<32U){
   ++packetLogs;IOLog("IOS7LEO TOUCH real-report seq=%u x=%u y=%u down=%u contacts=%u raw=%02x%02x%02x%02x%02x%02x%02x%02x%02x\n",
    report.sequence,(unsigned)report.x,(unsigned)report.y,(unsigned)report.down,(unsigned)report.contacts,
    report.raw[0],report.raw[1],report.raw[2],report.raw[3],report.raw[4],report.raw[5],report.raw[6],report.raw[7],report.raw[8]);
  }
  if(!opened){previousDown=false;lastContactNs=0;gN31LastContactInjected=false;continue;}
  if(!report.down && !previousDown){lastContactNs=0;gN31LastContactInjected=false;continue;}
  /* If the touch controller switched finger ID or signaled a fresh DOWN (raw[1]==3) while previousDown
   * was still true (missed UP during CPU load), emit UP for the previous contact first. */
  if(previousDown && report.down && (report.raw[0]!=lastFingerID || report.raw[1]==3U)){
   if(leo_touch_make_hid_packet(lastContactX,lastContactY,0,true,
      mach_absolute_time(),getRegistryEntryID(),&pendingPacket)){
    if(n31_enqueue_touch_packet(queue, &pendingPacket)) commitPacket();
   }
  }
  uint64_t ts = mach_absolute_time();
  if (lastValid && ts <= lastPacket.header.timeStamp + 1000000ULL) {
   ts = lastPacket.header.timeStamp + 1000000ULL;
  }
  if(!leo_touch_make_hid_packet(report.x,report.y,report.down,previousDown,
   ts,getRegistryEntryID(),&pendingPacket)){break;}
  bool enq_ok = n31_enqueue_touch_packet(queue, &pendingPacket);
  if(!enq_ok){
   pending=true;
   leo_touch_inc(&queueFailures);publishSnapshot();
   if(queueErrors<4U){++queueErrors;IOLog("IOS7LEO TOUCH queue-full-or-invalid; retained pending actual contact, no new hardware read\n");}
   break;
  }else{
   commitPacket();
   if(report.down){
    lastFingerID=report.raw[0];lastContactX=report.x;lastContactY=report.y;
    lastContactNs=mach_absolute_time();
    gN31LastContactInjected=false;
   }else{
    gN31LastContactInjected=false;
    lastContactNs=0;
   }
  }
 }
#else
 LeoTouchReport report;int result=leo_touch_transport_poll(&state,&report);
 if(result<0){
  publishSnapshot();
  if(transferLogs<4U){++transferLogs;IOLog("IOS7LEO TOUCH poll-error=%d stage=%u status=%08x diagnostic=%08x; no-synthetic-up\n",result,state.stage,state.last_status,state.last_diagnostic);}
  IOLockUnlock(lock);return;
 }
 if(result==0){IOLockUnlock(lock);return;}
 publishSnapshot();
 if(packetLogs<32U){
  ++packetLogs;IOLog("IOS7LEO TOUCH real-report seq=%u x=%u y=%u down=%u contacts=%u raw=%02x%02x%02x%02x%02x%02x%02x%02x%02x\n",
   report.sequence,(unsigned)report.x,(unsigned)report.y,(unsigned)report.down,(unsigned)report.contacts,
   report.raw[0],report.raw[1],report.raw[2],report.raw[3],report.raw[4],report.raw[5],report.raw[6],report.raw[7],report.raw[8]);
 }
 if(!opened){previousDown=false;IOLockUnlock(lock);return;}
 if(!report.down && !previousDown){IOLockUnlock(lock);return;}
 if(!leo_touch_make_hid_packet(report.x,report.y,report.down,previousDown,
  mach_absolute_time(),getRegistryEntryID(),&pendingPacket)){IOLockUnlock(lock);return;}
 bool enq_ok=queue->sane() && queue->enqueue(&pendingPacket,sizeof(pendingPacket));
 if(!enq_ok){
  pending=true;
  leo_touch_inc(&queueFailures);publishSnapshot();
  if(queueErrors<4U){++queueErrors;IOLog("IOS7LEO TOUCH queue-full-or-invalid; retained pending actual contact, no new hardware read\n");}
 }else commitPacket();
#endif
 IOLockUnlock(lock);
}
void IOHIDEventService::closeReader(void)
{
 opened=pending=previousDown=lastValid=false;
 leo_touch_inc(&queueEpoch);
 queue->discardAll();observedHead=0;
 publishSnapshot();
}
bool IOHIDEventService::claim(IOS7LeoHIDTouchClient *client)
{
 IOLockLock(lock);bool accepted=client && !consumer;if(accepted){consumer=client;clientPID=(unsigned)proc_selfpid();publishSnapshot();}IOLockUnlock(lock);return accepted;
}
void IOHIDEventService::unclaim(IOS7LeoHIDTouchClient *client)
{
 IOLockLock(lock);if(consumer==client){closeReader();consumer=0;clientPID=0;queue->setNotificationPort(MACH_PORT_NULL);publishSnapshot();}IOLockUnlock(lock);
}
IOReturn IOHIDEventService::setPort(IOS7LeoHIDTouchClient *client,mach_port_t port,UInt32 type)
{
 if(type)return kIOReturnUnsupported;
 IOLockLock(lock);
 if(consumer!=client){IOLockUnlock(lock);return kIOReturnNotAttached;}
 queue->setNotificationPort(port);leo_touch_inc(&notificationCalls);publishSnapshot();IOLockUnlock(lock);
 static unsigned logs;if(logs<8U){++logs;IOLog("IOS7LEO TOUCH notification-port type0 registered; not-event-delivery-proof\n");}
 return kIOReturnSuccess;
}
IOReturn IOHIDEventService::mapQueue(UInt32 type,IOOptionBits *options,IOMemoryDescriptor **memory)
{
 if(type || !options || !memory || !queueMemory)return kIOReturnBadArgument;
 queueMemory->retain();*options=0;*memory=queueMemory;
 IOLockLock(lock);leo_touch_inc(&mapCalls);publishSnapshot();IOLockUnlock(lock);
 static unsigned logs;if(logs<8U){++logs;IOLog("IOS7LEO TOUCH queue-map type0 bytes=%lu\n",(unsigned long)queueMemory->getLength());}
 return kIOReturnSuccess;
}
IOReturn IOHIDEventService::method(uint32_t selector,IOExternalMethodArguments *args)
{
 if(!args || args->structureInputDescriptor || args->structureOutputDescriptor)return kIOReturnBadArgument;
 static unsigned logs;if(logs<12U){++logs;IOLog("IOS7LEO TOUCH method=%u sin=%u stin=%u sout=%u stout=%u\n",selector,args->scalarInputCount,args->structureInputSize,args->scalarOutputCount,args->structureOutputSize);}
 if((selector==0 || selector==1) && args->scalarInputCount==1 && args->scalarInput &&
  !args->structureInputSize && !args->scalarOutputCount && !args->structureOutputSize){
  IOLockLock(lock);
  if(selector==0){if(!opened){closeReader();opened=true;}}
  else closeReader();
  publishSnapshot();
  IOLockUnlock(lock);
  static unsigned openLogs;if(openLogs<8U){++openLogs;IOLog("IOS7LEO TOUCH reader-%s selector=%u\n",selector==0?"open":"close",selector);}
  return kIOReturnSuccess;
 }
 if(selector==2 && args->scalarInputCount==2 && args->scalarInput && !args->structureInputSize &&
  !args->scalarOutputCount && args->structureOutput && args->structureOutputSize>=sizeof(lastPacket)){
  if(args->scalarInput[0]!=11 || args->scalarInput[1])return kIOReturnUnsupported;
  IOLockLock(lock);bool available=lastValid;
  if(available){memcpy(args->structureOutput,&lastPacket,sizeof(lastPacket));args->structureOutputSize=sizeof(lastPacket);}
  IOLockUnlock(lock);return available?kIOReturnSuccess:kIOReturnNotFound;
 }
 return kIOReturnUnsupported;
}
bool IOS7LeoHIDTouchClient::initWithTask(task_t task,void *security,UInt32 type,OSDictionary *properties)
{
 service=0;notification=MACH_PORT_NULL;clientLock=IOLockAlloc();
 return clientLock && IOUserClient::initWithTask(task,security,type,properties);
}
bool IOS7LeoHIDTouchClient::start(IOService *provider)
{
 if(!IOUserClient::start(provider))return false;
 IOHIDEventService *candidate=OSDynamicCast(IOHIDEventService,provider);
 if(!candidate)return false;
 IOLockLock(clientLock);bool accepted=candidate->claim(this);
 if(accepted)service=candidate;IOLockUnlock(clientLock);return accepted;
}
IOReturn IOS7LeoHIDTouchClient::clientClose(void)
{
 IOLockLock(clientLock);
 if(service){service->unclaim(this);service=0;}
 if(notification){releaseNotificationPort(notification);notification=MACH_PORT_NULL;}
 IOLockUnlock(clientLock);
 terminate();return kIOReturnSuccess;
}
void IOS7LeoHIDTouchClient::free(void)
{
 if(clientLock){
  IOLockLock(clientLock);if(service){service->unclaim(this);service=0;}
  if(notification){releaseNotificationPort(notification);notification=MACH_PORT_NULL;}
  IOLockUnlock(clientLock);IOLockFree(clientLock);clientLock=0;
 }
 IOUserClient::free();
}
IOService *IOS7LeoHIDTouchClient::getService(void)
{
 IOLockLock(clientLock);IOService *result=service;IOLockUnlock(clientLock);return result;
}
IOReturn IOS7LeoHIDTouchClient::registerNotificationPort(mach_port_t port,UInt32 type,io_user_reference_t)
{
 IOLockLock(clientLock);
 if(!service){IOLockUnlock(clientLock);return kIOReturnNotAttached;}
 IOReturn result=service->setPort(this,port,type);
 if(result==kIOReturnSuccess){if(notification)releaseNotificationPort(notification);notification=port;}
 IOLockUnlock(clientLock);
 return result;
}
IOReturn IOS7LeoHIDTouchClient::registerNotificationPort(mach_port_t port,UInt32 type,UInt32 refCon)
{
 return registerNotificationPort(port,type,(io_user_reference_t)refCon);
}
IOReturn IOS7LeoHIDTouchClient::clientMemoryForType(UInt32 type,IOOptionBits *options,IOMemoryDescriptor **memory)
{
 IOLockLock(clientLock);IOReturn result=service?service->mapQueue(type,options,memory):kIOReturnNotAttached;IOLockUnlock(clientLock);return result;
}
IOReturn IOS7LeoHIDTouchClient::externalMethod(uint32_t selector,IOExternalMethodArguments *args,
 IOExternalMethodDispatch *,OSObject *,void *)
{
 IOLockLock(clientLock);IOReturn result=service?service->method(selector,args):kIOReturnNotAttached;IOLockUnlock(clientLock);return result;
}
IOReturn IOHIDEventService::newUserClient(task_t task,void *security,UInt32 type,
 OSDictionary *properties,IOUserClient **handler)
{
 static unsigned logs;if(logs<8U){++logs;IOLog("IOS7LEO TOUCH client type=%u pid=%d\n",type,proc_selfpid());}
 /* iOS 7/8 uses type=0; iOS 9/10 IOHIDFamily uses 'HIDD' (0x48494444) */
 if((type && type != 0x48494444U) || !handler)return kIOReturnBadArgument;*handler=0;
 IOS7LeoHIDTouchClient *client=new IOS7LeoHIDTouchClient;if(!client)return kIOReturnNoMemory;
 if(!client->initWithTask(task,security,type,properties)){client->release();return kIOReturnNoMemory;}
 if(!client->attach(this)){client->release();return kIOReturnError;}
 if(!client->start(this)){client->detach(this);client->release();return kIOReturnExclusiveAccess;}
 *handler=client;return kIOReturnSuccess;
}
#if defined(BOARD_CONFIG_S5L8740_N31)
IOReturn IOHIDEventService::setProperties(OSObject *properties)
{
 OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
 if(dict){
  OSNumber *ri = OSDynamicCast(OSNumber, dict->getObject("ReportInterval"));
  if(ri){
   uint32_t us = ri->unsigned32BitValue();
   IOLockLock(lock);
   if(accelMode){
    if(us == 0U){ accelIntervalUs = 0U; accelExplicitRate = false; }
    else if(us < 20000U){ accelIntervalUs = 20000U; accelExplicitRate = true; }
    else if(us > 500000U){ accelIntervalUs = 500000U; accelExplicitRate = true; }
    else { accelIntervalUs = us; accelExplicitRate = true; }
    setProperty("ReportInterval", (unsigned long long)accelIntervalUs, 32);
    static unsigned riLogs;
    if(riLogs < 8U){ ++riLogs; IOLog("N31AccelHID: ReportInterval=%u -> %u us\n", (unsigned)us, (unsigned)accelIntervalUs); }
   }
   IOLockUnlock(lock);
   return kIOReturnSuccess;
  }
 }
 return IOService::setProperties(properties);
}
#endif
void ios7leo_register_hid_touch(IOService *platform)
{
 IOHIDEventService *service=new IOHIDEventService;if(!service)return;
 bool attached=service->init() && service->attach(platform);
 if(attached && service->start(platform)){
  service->registerService();service->notePublished();IOLog("IOS7LEO TOUCH published actual Type2A service\n");
 }else if(attached)service->detach(platform);
 service->release();
#if defined(BOARD_CONFIG_S5L8740_N31)
 IOHIDEventService *accel=new IOHIDEventService;
 if(accel){
  if(accel->init()){
   accel->setAccelMode(true);
   bool aatt=accel->attach(platform);
   if(aatt && accel->start(platform)){
    accel->registerService();
   }else if(aatt)accel->detach(platform);
  }
  accel->release();
 }
#endif
}
#endif
