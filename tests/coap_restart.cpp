// c++ -std=c++11 -Isrc -ffunction-sections -fdata-sections tests/coap_restart.cpp src/Thread.cpp -Wl,--gc-sections -o /tmp/restart && /tmp/restart
#include "NiusThread.h"
#include "openthread-core-config.h"
#include "openthread/coap.h"
#include "openthread/thread.h"
#include "ot_platform_arduino.h"
#include <cassert>

static otCoapResource *registered;
static int registrations;
static int posts;
static bool sent;
static bool marker;
static bool freed;
static otCoapCode method = OT_COAP_CODE_POST;
static otMessage *message;
static otError result = OT_ERROR_NONE;

extern "C" {
void nrfOtPlatformInit() {}
otInstance *otInstanceInitSingle() { return reinterpret_cast<otInstance *>(&registered); }
void otInstanceFinalize(otInstance *) { registered = nullptr; }
otError otThreadSetEnabled(otInstance *, bool) { return OT_ERROR_NONE; }
otError otIp6SetEnabled(otInstance *, bool) { return OT_ERROR_NONE; }
void otCoapAddResource(otInstance *, otCoapResource *r) { registered = r; ++registrations; }
otCoapCode otCoapMessageGetCode(const otMessage *) { return method; }
otCoapType otCoapMessageGetType(const otMessage *) { return OT_COAP_TYPE_NON_CONFIRMABLE; }
otMessage *otCoapNewMessage(otInstance *, const otMessageSettings *) { return message; }
otError otCoapMessageInitResponse(otMessage *, const otMessage *, otCoapType, otCoapCode) { return result; }
otError otCoapMessageSetPayloadMarker(otMessage *) { marker = true; return OT_ERROR_NONE; }
otError otCoapSendResponse(otInstance *, otMessage *, const otMessageInfo *) { sent = true; return OT_ERROR_NONE; }
otError otMessageAppend(otMessage *, const void *, uint16_t) { return OT_ERROR_NONE; }
void otMessageFree(otMessage *) { freed = true; }
uint16_t otMessageGetOffset(const otMessage *) { return 0; }
uint16_t otMessageRead(const otMessage *, uint16_t, void *, uint16_t) { return 0; }
}

int main() {
    message = reinterpret_cast<otMessage *>(&message);
    assert(Thread.begin() == ThreadClass::THREAD_OK);
    assert(Thread.onCoapPost("lamp", [](const char *) { ++posts; }) == ThreadClass::THREAD_OK);
    assert(registered && registrations == 1);
    registered->mHandler(registered->mContext, message, nullptr);
    assert(posts == 1);
    Thread.end();
    assert(!Thread.isAvailable());
    assert(Thread.begin() == ThreadClass::THREAD_OK);
    assert(Thread.onCoapGet("lamp", []() -> const char * { return nullptr; }) == ThreadClass::THREAD_OK);
    assert(registered && registrations == 2);
    registered->mHandler(registered->mContext, message, nullptr);
    assert(posts == 1); // the first instance's callback must be gone
    method = OT_COAP_CODE_GET;
    registered->mHandler(registered->mContext, message, nullptr);
    assert(sent && !marker);
    sent = false;
    result = OT_ERROR_NO_BUFS;
    registered->mHandler(registered->mContext, message, nullptr);
    assert(freed && !sent);
    Thread.end();
}
