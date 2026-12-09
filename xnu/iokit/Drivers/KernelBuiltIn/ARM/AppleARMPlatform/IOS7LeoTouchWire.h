#ifndef IOS7_LEO_TOUCH_WIRE_H
#define IOS7_LEO_TOUCH_WIRE_H
#include <stdint.h>
/* The original iOS7 ARM32 IOHIDEventCreateWithBytes contract: 28-byte
 * queue header followed by an 88-byte hand and an 88-byte finger. */
struct __attribute__((packed)) LeoHIDHeader {
 uint64_t timeStamp,senderID;
 uint32_t options,attributeLength,eventCount;
};
struct LeoHIDDigitizer {
 uint32_t size,type,options;
 uint8_t depth,reserved[3];
 int32_t x,y,z;
 uint32_t index,transducerType,identity,eventMask,childEventMask,buttons;
 int32_t pressure,auxiliaryPressure,twist;
 uint32_t orientationType;
 int32_t quality,density,irregularity,majorRadius,minorRadius;
};
struct __attribute__((packed)) LeoHIDPacket {
 LeoHIDHeader header;
 LeoHIDDigitizer hand,finger;
};
#if defined(BOARD_CONFIG_S5L8740_N31)
struct __attribute__((packed)) N31HIDKeyboard {
 uint32_t size,type,options;
 uint8_t depth,reserved[3];
 uint16_t usagePage,usage;
 uint32_t down;
};
struct __attribute__((packed)) N31HIDButtonPacket {
 LeoHIDHeader header;
 N31HIDKeyboard key;
};
typedef char N31HIDKeyboard24[(sizeof(N31HIDKeyboard)==24)?1:-1];
typedef char N31HIDButton52[(sizeof(N31HIDButtonPacket)==52)?1:-1];

/* iOS 4.2.1 IOHIDEventCreateWithData wire contract (verified against
 * iOS 4.2.1 IOKit.framework wire layout):
 * 24-byte header (no attributeLength) + 92-byte digitizers (options at +0x10)
 * or 28-byte keyboard (usagePage/usage/down at +0x14/+0x16/+0x18). */
struct __attribute__((packed)) N31IOS4HIDHeader {
 uint64_t timeStamp,senderID;
 uint32_t options,eventCount;
};
struct __attribute__((packed)) N31IOS4HIDDigitizer {
 uint32_t size,type,reserved0,reserved1,options;
 int32_t x,y,z;
 uint32_t index,transducerType,identity,eventMask,childEventMask,buttons;
 int32_t pressure,auxiliaryPressure,twist;
 uint32_t orientationType;
 int32_t quality,density,irregularity,majorRadius,minorRadius;
};
struct __attribute__((packed)) N31IOS4HIDTouchPacket {
 N31IOS4HIDHeader header;
 N31IOS4HIDDigitizer hand,finger;
};
struct __attribute__((packed)) N31IOS4HIDKeyboard {
 uint32_t size,type,reserved0,reserved1,options;
 uint16_t usagePage,usage;
 uint32_t down;
};
struct __attribute__((packed)) N31IOS4HIDButtonPacket {
 N31IOS4HIDHeader header;
 N31IOS4HIDKeyboard key;
};
struct __attribute__((packed)) N31IOS4HIDAccelerometer {
 uint32_t size,type,reserved0,reserved1,options;
 int32_t  x,y,z;
};
struct __attribute__((packed)) N31IOS2HIDTouchPacket {
 N31IOS4HIDHeader header;
 N31IOS4HIDDigitizer hand,finger;
 N31IOS4HIDAccelerometer trans;
};
struct __attribute__((packed)) N31IOS4HIDAccelPacket {
 N31IOS4HIDHeader header;
 N31IOS4HIDAccelerometer accel;
};
typedef char N31IOS4HIDHeader24[(sizeof(N31IOS4HIDHeader)==24)?1:-1];
typedef char N31IOS4HIDDigitizer92[(sizeof(N31IOS4HIDDigitizer)==92)?1:-1];
typedef char N31IOS4HIDTouch208[(sizeof(N31IOS4HIDTouchPacket)==208)?1:-1];
typedef char N31IOS2HIDTouch240[(sizeof(N31IOS2HIDTouchPacket)==240)?1:-1];
typedef char N31IOS4HIDKeyboard28[(sizeof(N31IOS4HIDKeyboard)==28)?1:-1];
typedef char N31IOS4HIDButton52[(sizeof(N31IOS4HIDButtonPacket)==52)?1:-1];
typedef char N31IOS4HIDAccel32[(sizeof(N31IOS4HIDAccelerometer)==32)?1:-1];
typedef char N31IOS4HIDAccelPkt56[(sizeof(N31IOS4HIDAccelPacket)==56)?1:-1];

/* iOS 4.3.x & iOS 5.1.1 IOHIDEventCreateWithData wire contract (verified against
 * iOS 4.3.5 and iOS 5.1.1 IOKit wire layout): same 24-byte header, but each event adds a
 * 4-byte `depth` word at +0x14 (digitizer=96B, keyboard=32B, accel=36B). */
struct __attribute__((packed)) N31IOS43HIDDigitizer {
 uint32_t size,type,reserved0,reserved1,options,depth;
 int32_t x,y,z;
 uint32_t index,transducerType,identity,eventMask,childEventMask,buttons;
 int32_t pressure,auxiliaryPressure,twist;
 uint32_t orientationType;
 int32_t quality,density,irregularity,majorRadius,minorRadius;
};
struct __attribute__((packed)) N31IOS43HIDTouchPacket {
 N31IOS4HIDHeader header;
 N31IOS43HIDDigitizer hand,finger;
};
struct __attribute__((packed)) N31IOS43HIDKeyboard {
 uint32_t size,type,reserved0,reserved1,options,depth;
 uint16_t usagePage,usage;
 uint32_t down;
};
struct __attribute__((packed)) N31IOS43HIDButtonPacket {
 N31IOS4HIDHeader header;
 N31IOS43HIDKeyboard key;
};
struct __attribute__((packed)) N31IOS43HIDAccelerometer {
 uint32_t size,type,reserved0,reserved1,options,depth;
 int32_t  x,y,z;
};
struct __attribute__((packed)) N31IOS43HIDAccelPacket {
 N31IOS4HIDHeader header;
 N31IOS43HIDAccelerometer accel;
};
typedef char N31IOS43HIDDigitizer96[(sizeof(N31IOS43HIDDigitizer)==96)?1:-1];
typedef char N31IOS43HIDTouch216[(sizeof(N31IOS43HIDTouchPacket)==216)?1:-1];
typedef char N31IOS43HIDKeyboard32[(sizeof(N31IOS43HIDKeyboard)==32)?1:-1];
typedef char N31IOS43HIDButton56[(sizeof(N31IOS43HIDButtonPacket)==56)?1:-1];
typedef char N31IOS43HIDAccel36[(sizeof(N31IOS43HIDAccelerometer)==36)?1:-1];
typedef char N31IOS43HIDAccelPkt60[(sizeof(N31IOS43HIDAccelPacket)==60)?1:-1];

/* iOS 6.1.6 IOHIDEventCreateWithData wire contract (verified against iOS 6.1.6
 * IOKit wire layout): 16-byte header
 * (timeStamp:8, options:4, eventCount:4), 104-byte digitizer (options at +0x10,
 * depth at +0x14, x/y/z at +0x20/+0x24/+0x28), 40-byte keyboard (options bit 16
 * = down, usagePage/usage/down at +0x20/+0x22/+0x24), 44-byte accelerometer. */
struct __attribute__((packed)) N31IOS6HIDHeader {
 uint64_t timeStamp;
 uint32_t options,eventCount;
};
struct __attribute__((packed)) N31IOS6HIDDigitizer {
 uint32_t size,type,reserved0,reserved1,options;
 uint8_t  depth,reserved_d[3];
 uint32_t reserved2,reserved3;
 int32_t  x,y,z;
 uint32_t index,transducerType,identity,eventMask,childEventMask,buttons;
 int32_t  pressure,auxiliaryPressure,twist;
 uint32_t orientationType;
 int32_t  quality,density,irregularity,majorRadius,minorRadius;
};
struct __attribute__((packed)) N31IOS6HIDTouchPacket {
 N31IOS6HIDHeader header;
 N31IOS6HIDDigitizer hand,finger;
};
struct __attribute__((packed)) N31IOS6HIDKeyboard {
 uint32_t size,type,reserved0,reserved1,options;
 uint8_t  depth,reserved_d[3];
 uint32_t reserved2,reserved3;
 uint16_t usagePage,usage;
 uint32_t down;
};
struct __attribute__((packed)) N31IOS6HIDButtonPacket {
 N31IOS6HIDHeader header;
 N31IOS6HIDKeyboard key;
};
struct __attribute__((packed)) N31IOS6HIDAccelerometer {
 uint32_t size,type,reserved0,reserved1,options;
 uint8_t  depth,reserved_d[3];
 uint32_t reserved2,reserved3;
 int32_t  x,y,z;
};
struct __attribute__((packed)) N31IOS6HIDAccelPacket {
 N31IOS6HIDHeader header;
 N31IOS6HIDAccelerometer accel;
};
typedef char N31IOS6HIDHeader16[(sizeof(N31IOS6HIDHeader)==16)?1:-1];
typedef char N31IOS6HIDDigitizer104[(sizeof(N31IOS6HIDDigitizer)==104)?1:-1];
typedef char N31IOS6HIDTouch224[(sizeof(N31IOS6HIDTouchPacket)==224)?1:-1];
typedef char N31IOS6HIDKeyboard40[(sizeof(N31IOS6HIDKeyboard)==40)?1:-1];
typedef char N31IOS6HIDButton56[(sizeof(N31IOS6HIDButtonPacket)==56)?1:-1];
typedef char N31IOS6HIDAccel44[(sizeof(N31IOS6HIDAccelerometer)==44)?1:-1];
typedef char N31IOS6HIDAccelPkt60[(sizeof(N31IOS6HIDAccelPacket)==60)?1:-1];

#ifdef __cplusplus
extern "C" volatile uint32_t gN31DetectedIOSMajor;
#else
extern volatile uint32_t gN31DetectedIOSMajor;
#endif

static void n31_convert_touch_to_ios4(const LeoHIDPacket *src, N31IOS4HIDTouchPacket *dst)
{
 N31IOS4HIDTouchPacket zero={};*dst=zero;
 dst->header.timeStamp=src->header.timeStamp;
 dst->header.senderID=src->header.senderID;
 dst->header.options=src->header.options;
 dst->header.eventCount=src->header.eventCount;
 const LeoHIDDigitizer *s[2]={&src->hand,&src->finger};
 N31IOS4HIDDigitizer *d[2]={&dst->hand,&dst->finger};
 const uint32_t iosMajor = gN31DetectedIOSMajor;
 for(unsigned i=0;i<2;i++){
  d[i]->size=sizeof(N31IOS4HIDDigitizer);
  d[i]->type=(iosMajor == 1U) ? 10U : s[i]->type;
  d[i]->options=s[i]->options;
  if (iosMajor == 1U || iosMajor == 2U) {
   /* iPhone OS 1.1.5 & 2.2.1 SpringBoard use raw pixel coordinates [0, GSMainScreenSize-1]. */
   d[i]->x = (int32_t)((int64_t)s[i]->x * 240LL);
   d[i]->y = (int32_t)((int64_t)s[i]->y * 432LL);
  } else if (iosMajor == 3U) {
   /* iOS 3.1.3 SpringBoard scales 0..320 x 0..480 reference pixels by (screenW/320, screenH/480). */
   d[i]->x = (int32_t)((int64_t)s[i]->x * 320LL);
   d[i]->y = (int32_t)((int64_t)s[i]->y * 480LL);
  } else {
   /* iOS 4.x expects normalized 0.0..1.0 in 16.16 fixed-point. */
   d[i]->x = s[i]->x;
   d[i]->y = s[i]->y;
  }
  d[i]->z=s[i]->z;
  d[i]->index=s[i]->index;
  d[i]->transducerType=(i==1)?34U:s[i]->transducerType;
  d[i]->identity=s[i]->identity;
  d[i]->eventMask=s[i]->eventMask;
  d[i]->childEventMask=s[i]->childEventMask;
  d[i]->buttons=s[i]->buttons;
  d[i]->pressure=s[i]->pressure;
  d[i]->auxiliaryPressure=s[i]->auxiliaryPressure;
  d[i]->twist=s[i]->twist;
  d[i]->orientationType=s[i]->orientationType;
  d[i]->quality=s[i]->quality;
  d[i]->density=s[i]->density;
  d[i]->irregularity=s[i]->irregularity;
  d[i]->majorRadius=s[i]->majorRadius;
  d[i]->minorRadius=s[i]->minorRadius;
 }
}

static size_t n31_convert_touch_to_ios4_ex(const LeoHIDPacket *src, N31IOS2HIDTouchPacket *dst)
{
 static int32_t sPrevX = 0, sPrevY = 0;
 static bool sHavePrev = false;
 N31IOS2HIDTouchPacket zero = {}; *dst = zero;
 n31_convert_touch_to_ios4(src, (N31IOS4HIDTouchPacket *)dst);
 if (gN31DetectedIOSMajor != 1U && gN31DetectedIOSMajor != 2U) {
  return sizeof(N31IOS4HIDTouchPacket);
 }
 /* iPhone OS 2.2.1 SpringBoard drops 1-finger TouchMoved events
  * unless a child kIOHIDEventTypeTranslation (type 4) carries nonzero (dx, dy). */
 int32_t dx = 0, dy = 0;
 bool isDown = (src->finger.pressure != 0);
 bool isEdge = ((src->hand.eventMask & 2U) != 0);
 if (isDown && !isEdge && sHavePrev) {
  dx = dst->hand.x - sPrevX;
  dy = dst->hand.y - sPrevY;
 }
 sPrevX = dst->hand.x;
 sPrevY = dst->hand.y;
 sHavePrev = isDown;
 dst->header.eventCount = 3U;
 dst->trans.size = sizeof(N31IOS4HIDAccelerometer);
 dst->trans.type = 4U; /* kIOHIDEventTypeTranslation */
 dst->trans.options = 0U;
 dst->trans.x = dx;
 dst->trans.y = dy;
 dst->trans.z = 0;
 return sizeof(N31IOS2HIDTouchPacket);
}

static bool n31_make_ios4_button_packet(uint16_t usagePage,uint16_t usage,uint32_t down,
 uint64_t timestamp,uint64_t sender,N31IOS4HIDButtonPacket *packet)
{
 if(!packet || !timestamp || !sender)return false;
 N31IOS4HIDButtonPacket zero={};*packet=zero;
 packet->header.timeStamp=timestamp;
 packet->header.senderID=sender;
 packet->header.options=1U;
 packet->header.eventCount=1U;
 packet->key.size=sizeof(N31IOS4HIDKeyboard);
 packet->key.type=3U;
 packet->key.options=1U;
 packet->key.usagePage=usagePage;
 packet->key.usage=usage;
 packet->key.down=down?1U:0U;
 return true;
}

static bool n31_make_ios4_accel_packet(int32_t x_q16,int32_t y_q16,int32_t z_q16,
 uint64_t timestamp,uint64_t sender,N31IOS4HIDAccelPacket *packet)
{
 if(!packet || !timestamp || !sender)return false;
 N31IOS4HIDAccelPacket zero={};*packet=zero;
 packet->header.timeStamp=timestamp;
 packet->header.senderID=sender;
 packet->header.options=1U;
 packet->header.eventCount=1U;
 packet->accel.size=sizeof(N31IOS4HIDAccelerometer);
 packet->accel.type=13U; /* kIOHIDEventTypeAccelerometer */
 packet->accel.options=0U;
 packet->accel.x=x_q16;
 packet->accel.y=y_q16;
 packet->accel.z=z_q16;
 return true;
}

static void n31_convert_touch_to_ios43(const LeoHIDPacket *src, N31IOS43HIDTouchPacket *dst)
{
 N31IOS43HIDTouchPacket zero={};*dst=zero;
 dst->header.timeStamp=src->header.timeStamp;
 dst->header.senderID=src->header.senderID;
 dst->header.options=src->header.options;
 dst->header.eventCount=src->header.eventCount;
 const LeoHIDDigitizer *s[2]={&src->hand,&src->finger};
 N31IOS43HIDDigitizer *d[2]={&dst->hand,&dst->finger};
 for(unsigned i=0;i<2;i++){
  d[i]->size=sizeof(N31IOS43HIDDigitizer);
  d[i]->type=s[i]->type;
  d[i]->options=s[i]->options;
  d[i]->depth=i; /* 0 = hand root, 1 = finger child */
  d[i]->x=s[i]->x;
  d[i]->y=s[i]->y;
  d[i]->z=s[i]->z;
  d[i]->index=s[i]->index;
  d[i]->transducerType=(i==1)?34U:s[i]->transducerType;
  d[i]->identity=s[i]->identity;
  d[i]->eventMask=s[i]->eventMask;
  d[i]->childEventMask=s[i]->childEventMask;
  d[i]->buttons=s[i]->buttons;
  d[i]->pressure=s[i]->pressure;
  d[i]->auxiliaryPressure=s[i]->auxiliaryPressure;
  d[i]->twist=s[i]->twist;
  d[i]->orientationType=s[i]->orientationType;
  d[i]->quality=s[i]->quality;
  d[i]->density=s[i]->density;
  d[i]->irregularity=s[i]->irregularity;
  d[i]->majorRadius=s[i]->majorRadius;
  d[i]->minorRadius=s[i]->minorRadius;
 }
}

static bool n31_make_ios43_button_packet(uint16_t usagePage,uint16_t usage,uint32_t down,
 uint64_t timestamp,uint64_t sender,N31IOS43HIDButtonPacket *packet)
{
 if(!packet || !timestamp || !sender)return false;
 N31IOS43HIDButtonPacket zero={};*packet=zero;
 packet->header.timeStamp=timestamp;
 packet->header.senderID=sender;
 packet->header.options=1U;
 packet->header.eventCount=1U;
 packet->key.size=sizeof(N31IOS43HIDKeyboard);
 packet->key.type=3U;
 packet->key.options=1U;
 packet->key.depth=0U;
 packet->key.usagePage=usagePage;
 packet->key.usage=usage;
 packet->key.down=down?1U:0U;
 return true;
}

static bool n31_make_ios43_accel_packet(int32_t x_q16,int32_t y_q16,int32_t z_q16,
 uint64_t timestamp,uint64_t sender,N31IOS43HIDAccelPacket *packet)
{
 if(!packet || !timestamp || !sender)return false;
 N31IOS43HIDAccelPacket zero={};*packet=zero;
 packet->header.timeStamp=timestamp;
 packet->header.senderID=sender;
 packet->header.options=1U;
 packet->header.eventCount=1U;
 packet->accel.size=sizeof(N31IOS43HIDAccelerometer);
 packet->accel.type=13U;
 packet->accel.options=0U;
 packet->accel.depth=0U;
 packet->accel.x=x_q16;
 packet->accel.y=y_q16;
 packet->accel.z=z_q16;
 return true;
}

static void n31_convert_touch_to_ios6(const LeoHIDPacket *src, N31IOS6HIDTouchPacket *dst)
{
 N31IOS6HIDTouchPacket zero={};*dst=zero;
 dst->header.timeStamp=src->header.timeStamp;
 dst->header.options=src->header.options;
 dst->header.eventCount=src->header.eventCount;
 const LeoHIDDigitizer *s[2]={&src->hand,&src->finger};
 N31IOS6HIDDigitizer *d[2]={&dst->hand,&dst->finger};
 for(unsigned i=0;i<2;i++){
  d[i]->size=sizeof(N31IOS6HIDDigitizer);
  d[i]->type=s[i]->type;
  d[i]->options=s[i]->options;
  d[i]->depth=(uint8_t)i;
  d[i]->x=s[i]->x;
  d[i]->y=s[i]->y;
  d[i]->z=s[i]->z;
  d[i]->index=s[i]->index;
  d[i]->transducerType=s[i]->transducerType;
  d[i]->identity=s[i]->identity;
  d[i]->eventMask=s[i]->eventMask;
  d[i]->childEventMask=s[i]->childEventMask;
  d[i]->buttons=s[i]->buttons;
  d[i]->pressure=s[i]->pressure;
  d[i]->auxiliaryPressure=s[i]->auxiliaryPressure;
  d[i]->twist=s[i]->twist;
  d[i]->orientationType=s[i]->orientationType;
  d[i]->quality=s[i]->quality;
  d[i]->density=s[i]->density;
  d[i]->irregularity=s[i]->irregularity;
  d[i]->majorRadius=s[i]->majorRadius;
  d[i]->minorRadius=s[i]->minorRadius;
 }
}

static bool n31_make_ios6_button_packet(uint16_t usagePage,uint16_t usage,uint32_t down,
 uint64_t timestamp,N31IOS6HIDButtonPacket *packet)
{
 if(!packet || !timestamp)return false;
 N31IOS6HIDButtonPacket zero={};*packet=zero;
 packet->header.timeStamp=timestamp;
 packet->header.options=1U;
 packet->header.eventCount=1U;
 packet->key.size=sizeof(N31IOS6HIDKeyboard);
 packet->key.type=3U;
 packet->key.options=1U;
 packet->key.depth=0U;
 packet->key.usagePage=usagePage;
 packet->key.usage=usage;
 packet->key.down=down?1U:0U;
 return true;
}

static bool n31_make_ios6_accel_packet(int32_t x_q16,int32_t y_q16,int32_t z_q16,
 uint64_t timestamp,N31IOS6HIDAccelPacket *packet)
{
 if(!packet || !timestamp)return false;
 N31IOS6HIDAccelPacket zero={};*packet=zero;
 packet->header.timeStamp=timestamp;
 packet->header.options=1U;
 packet->header.eventCount=1U;
 packet->accel.size=sizeof(N31IOS6HIDAccelerometer);
 packet->accel.type=13U;
 packet->accel.options=0U;
 packet->accel.depth=0U;
 packet->accel.x=x_q16;
 packet->accel.y=y_q16;
 packet->accel.z=z_q16;
 return true;
}

static bool n31_make_button_packet(uint16_t usagePage,uint16_t usage,uint32_t down,
 uint64_t timestamp,uint64_t sender,N31HIDButtonPacket *packet)
{
 if(!packet || !timestamp || !sender)return false;
 N31HIDButtonPacket zero={};*packet=zero;
 packet->header.timeStamp=timestamp;
 packet->header.senderID=sender;
 packet->header.options=1U;
 packet->header.eventCount=1;
 packet->key.size=sizeof(N31HIDKeyboard);
 packet->key.type=3; /* kIOHIDEventTypeKeyboard */
 packet->key.options=1U;
 packet->key.depth=0;
 packet->key.usagePage=usagePage;
 packet->key.usage=usage;
 packet->key.down=down?1U:0U;
 return true;
}

/* iOS 8+ ARM32 IOHIDEventCreateWithBytes wire contract (verified against iOS 8.4.1
 * IOKit _IOHIDEventCreate min_size table and
 * _IOHIDEventCreateDigitizerFingerEventWithQuality):
 * 28B header + 92B digitizer (LeoHIDDigitizer + trailing qualityRadiiAccuracy)
 * + 24B keyboard (identical to iOS 7) + 40B accelerometer. */
struct N31IOS8HIDDigitizer {
 uint32_t size,type,options;
 uint8_t depth,reserved[3];
 int32_t x,y,z;
 uint32_t index,transducerType,identity,eventMask,childEventMask,buttons;
 int32_t pressure,auxiliaryPressure,twist;
 uint32_t orientationType;
 int32_t quality,density,irregularity,majorRadius,minorRadius;
 int32_t qualityRadiiAccuracy;
};
struct __attribute__((packed)) N31IOS8HIDTouchPacket {
 LeoHIDHeader header;
 N31IOS8HIDDigitizer hand,finger;
};
struct __attribute__((packed)) N31IOS8HIDAccelerometer {
 uint32_t size,type,options;
 uint8_t depth,reserved[3];
 int32_t x,y,z;
 uint32_t accelType,accelSubType,sequence;
};
struct __attribute__((packed)) N31IOS8HIDAccelPacket {
 LeoHIDHeader header;
 N31IOS8HIDAccelerometer accel;
};
typedef char N31IOS8HIDDigitizer92[(sizeof(N31IOS8HIDDigitizer)==92)?1:-1];
typedef char N31IOS8HIDTouch212[(sizeof(N31IOS8HIDTouchPacket)==212)?1:-1];
typedef char N31IOS8HIDAccel40[(sizeof(N31IOS8HIDAccelerometer)==40)?1:-1];

static void n31_convert_touch_to_ios8(const LeoHIDPacket *src, N31IOS8HIDTouchPacket *dst)
{
 N31IOS8HIDTouchPacket zero={};*dst=zero;
 dst->header=src->header;
 memcpy(&dst->hand, &src->hand, sizeof(LeoHIDDigitizer));
 dst->hand.size=sizeof(N31IOS8HIDDigitizer);
 dst->hand.qualityRadiiAccuracy=0;
 memcpy(&dst->finger, &src->finger, sizeof(LeoHIDDigitizer));
 dst->finger.size=sizeof(N31IOS8HIDDigitizer);
 dst->finger.qualityRadiiAccuracy=0;
}

/* iOS 9.3.5 IOHIDEventCreateWithBytes / CreateDigitizerEvent wire contract
 * (iOS 9.3.5 IOKit wire layout):
 * 28-byte header + 104-byte (0x68) digitizers (same fields as iOS 8 + 12 trailing bytes). */
struct __attribute__((packed)) N31IOS9HIDDigitizer {
 N31IOS8HIDDigitizer base;
 uint32_t generationCount, willUpdateMask, didUpdateMask;
};
struct __attribute__((packed)) N31IOS9HIDTouchPacket {
 LeoHIDHeader header;
 N31IOS9HIDDigitizer hand, finger;
};
typedef char N31IOS9HIDDigitizer104[(sizeof(N31IOS9HIDDigitizer)==104)?1:-1];
typedef char N31IOS9HIDTouch236[(sizeof(N31IOS9HIDTouchPacket)==236)?1:-1];

struct __attribute__((packed)) N31IOS10HIDKeyboard {
 N31HIDKeyboard base;
 uint32_t pad0, pad1;
};
struct __attribute__((packed)) N31IOS10HIDButtonPacket {
 LeoHIDHeader header;
 N31IOS10HIDKeyboard key;
};
typedef char N31IOS10HIDKeyboard32[(sizeof(N31IOS10HIDKeyboard)==32)?1:-1];
typedef char N31IOS10HIDButton60[(sizeof(N31IOS10HIDButtonPacket)==60)?1:-1];

static bool n31_make_ios10_button_packet(uint16_t usagePage,uint16_t usage,uint32_t down,
 uint64_t timestamp,uint64_t sender,N31IOS10HIDButtonPacket *packet)
{
 if(!packet || !timestamp || !sender)return false;
 N31IOS10HIDButtonPacket zero={};*packet=zero;
 packet->header.timeStamp=timestamp;
 packet->header.senderID=sender;
 packet->header.options=1U;
 packet->header.eventCount=1;
 packet->key.base.size=sizeof(N31IOS10HIDKeyboard);
 packet->key.base.type=3; /* kIOHIDEventTypeKeyboard */
 packet->key.base.options=1U;
 packet->key.base.depth=0;
 packet->key.base.usagePage=usagePage;
 packet->key.base.usage=usage;
 packet->key.base.down=down?1U:0U;
 return true;
}

static void n31_convert_touch_to_ios9(const LeoHIDPacket *src, N31IOS9HIDTouchPacket *dst)
{
 N31IOS9HIDTouchPacket zero={};*dst=zero;
 dst->header=src->header;
 memcpy(&dst->hand.base, &src->hand, sizeof(LeoHIDDigitizer));
 dst->hand.base.size=sizeof(N31IOS9HIDDigitizer);
 memcpy(&dst->finger.base, &src->finger, sizeof(LeoHIDDigitizer));
 dst->finger.base.size=sizeof(N31IOS9HIDDigitizer);
}

static bool n31_make_ios8_accel_packet(int32_t x_q16,int32_t y_q16,int32_t z_q16,
 uint64_t timestamp,uint64_t sender,N31IOS8HIDAccelPacket *packet)
{
 if(!packet || !timestamp || !sender)return false;
 N31IOS8HIDAccelPacket zero={};*packet=zero;
 packet->header.timeStamp=timestamp;
 packet->header.senderID=sender;
 packet->header.options=0U;
 packet->header.eventCount=1U;
 packet->accel.size=sizeof(N31IOS8HIDAccelerometer);
 packet->accel.type=13U;
 packet->accel.x=x_q16;
 packet->accel.y=y_q16;
 packet->accel.z=z_q16;
 return true;
}
#endif
typedef char LeoHIDHeader28[(sizeof(LeoHIDHeader)==28)?1:-1];
typedef char LeoHIDDigitizer88[(sizeof(LeoHIDDigitizer)==88)?1:-1];
typedef char LeoHIDPacket204[(sizeof(LeoHIDPacket)==204)?1:-1];
typedef char LeoHIDCount24[(__builtin_offsetof(LeoHIDHeader,eventCount)==24)?1:-1];
/* Only validated real portrait reports may reach this serializer. The caller
 * suppresses idle-up reports and commits previousDown only after enqueue.
 * No guessed display UUID, client identity or gesture metadata is inserted. */
static bool leo_touch_make_hid_packet(uint32_t x,uint32_t y,uint32_t down,
 bool previousDown,uint64_t timestamp,uint64_t sender,LeoHIDPacket *packet)
{
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
 if(!packet || x>=2560U || y>=1600U || down>1U || !timestamp || !sender)return false;   /* panel pixels */
#elif defined(BOARD_CONFIG_S5L8740_N31)
 if(!packet || x>=240U || y>=432U || down>1U || !timestamp || !sender)return false;
#else
 if(!packet || x>=480U || y>=800U || down>1U || !timestamp || !sender)return false;
#endif
 if(!down && !previousDown)return false;
 uint32_t options=1U|16U|0x80000U|(down?0x30000U:0U);
 /* On finger lift (down==0), emit Range|Touch (3U) without Position (4U) so
  * UIKit's UIPanGestureRecognizer preserves the finger's release flick velocity
  * instead of computing dx=0 at lift and stalling swipes midway! */
 uint32_t mask=down?(4U|(!previousDown?(3U|(1U<<5)):0U)):3U;
 LeoHIDPacket zero={};*packet=zero;
 packet->header.timeStamp=timestamp;packet->header.senderID=sender;
 packet->header.options=options|2U;packet->header.eventCount=2;
 LeoHIDDigitizer hand={};hand.size=sizeof(hand);hand.type=11;
 hand.options=options|2U;
#if defined(BOARD_CONFIG_EXYNOS5420_CHAGALL)
 hand.x=(int32_t)(x*65536U/2559U);hand.y=(int32_t)(y*65536U/1599U);
#elif defined(BOARD_CONFIG_S5L8740_N31)
 hand.x=(int32_t)(x*65536U/239U);hand.y=(int32_t)(y*65536U/431U);
#else
 hand.x=(int32_t)(x*65536U/479U);hand.y=(int32_t)(y*65536U/799U);
#endif
 hand.transducerType=3;hand.eventMask=hand.childEventMask=mask;
 packet->hand=hand;
 LeoHIDDigitizer finger=hand;finger.options=options;finger.depth=1;
 finger.index=1;finger.identity=1;finger.transducerType=2;finger.childEventMask=0;
 finger.pressure=down?65536:0;finger.orientationType=2;
 finger.quality=finger.density=finger.irregularity=65536;
 finger.majorRadius=finger.minorRadius=5*65536;
 packet->finger=finger;return true;
}
#endif
