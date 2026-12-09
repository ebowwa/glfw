//========================================================================
// GLFW 3.6 Cocoa - www.glfw.org
//------------------------------------------------------------------------
// Copyright (c) 2009-2019 Camilla Löwy <elmindreda@glfw.org>
// Copyright (c) 2012 Torsten Walluhn <tw@mad-cad.net>
//
// This software is provided 'as-is', without any express or implied
// warranty. In no event will the authors be held liable for any damages
// arising from the use of this software.
//
// Permission is granted to anyone to use this software for any purpose,
// including commercial applications, and to alter it and redistribute it
// freely, subject to the following restrictions:
//
// 1. The origin of this software must not be misrepresented; you must not
//    claim that you wrote the original software. If you use this software
//    in a product, an acknowledgment in the product documentation would
//    be appreciated but is not required.
//
// 2. Altered source versions must be plainly marked as such, and must not
//    be misrepresented as being the original software.
//
// 3. This notice may not be removed or altered from any source
//    distribution.
//
//========================================================================

#include "internal.h"

#if defined(_GLFW_COCOA)

#include <unistd.h>
#include <ctype.h>
#include <string.h>

#include <mach/mach.h>
#include <mach/mach_error.h>
#include <pthread.h>

#include <CoreFoundation/CoreFoundation.h>
#include <Kernel/IOKit/hidsystem/IOHIDUsageTables.h>


// Joystick element information
//
typedef struct _GLFWjoyelementNS
{
    IOHIDElementRef native;
    uint32_t        page;
    uint32_t        usage;
    int             index;
    long            minimum;
    long            maximum;

} _GLFWjoyelementNS;


// DualSense connected over Bluetooth
//
// The controller streams input report 0x31, which its report descriptor does not
// describe (it only covers the USB report 0x01, with the whole 0x31 report as an
// opaque vendor field).  macOS nevertheless fills the report 0x01 element values
// from the stream and gets them wrong (face buttons stuck on, triggers swapped),
// so the raw report is parsed instead.  Layout from the Linux driver
// (drivers/hid/hid-playstation.c, struct dualsense_input_report):
//
//   [0]     report id 0x31
//   [1]     sequence tag
//   [2..5]  x, y, rx, ry       left and right stick, 0..255
//   [6..7]  z, rz              L2 and R2, 0..255
//   [8]     sequence
//   [9]     hat in the low nibble (0..7, 8 neutral), Square/Cross/Circle/Triangle
//   [10]    L1, R1, L2, R2, Create, Options, L3, R3
//   [11]    PS, touchpad, mute button
//
#define DS_VENDOR 0x054c
#define DS_PRODUCT 0x0ce6
#define DS_REPORT_ID 0x31
#define DS_REPORT_SIZE ((CFIndex) sizeof(((_GLFWjoystickNS*) 0)->rawReport))

// Input reports are delivered by a run loop source that only fires while its run
// loop waits, and pollEventsNS never waits.  Devices that need raw reports are
// therefore scheduled on a run loop owned by a dedicated thread, so that the
// main thread only ever reads the most recent report.
//
static CFRunLoopRef reportRunLoop = NULL;
static pthread_mutex_t reportLoopLock;
static pthread_cond_t  reportLoopCond;
static GLFWbool        reportLoopReady = GLFW_FALSE;
static pthread_t      reportThread;

static void* reportThreadMain(void* unused)
{
    pthread_mutex_lock(&reportLoopLock);
    reportRunLoop = CFRunLoopGetCurrent();
    reportLoopReady = GLFW_TRUE;
    pthread_cond_broadcast(&reportLoopCond);
    pthread_mutex_unlock(&reportLoopLock);

    CFRunLoopRun();
    return NULL;
}

static GLFWbool startReportThread(void)
{
    if (reportRunLoop)
        return GLFW_TRUE;

    pthread_mutex_lock(&reportLoopLock);
    if (!reportLoopReady)
    {
        if (pthread_create(&reportThread, NULL, reportThreadMain, NULL) != 0)
        {
            pthread_mutex_unlock(&reportLoopLock);
            return GLFW_FALSE;
        }
        while (!reportLoopReady)
            pthread_cond_wait(&reportLoopCond, &reportLoopLock);
    }
    pthread_mutex_unlock(&reportLoopLock);
    return GLFW_TRUE;
}

static void stopReportThread(void)
{
    if (reportRunLoop)
    {
        CFRunLoopStop(reportRunLoop);
        pthread_join(reportThread, NULL);
        reportRunLoop = NULL;
        reportLoopReady = GLFW_FALSE;
    }
}

// Returns the value the specified element would have in the last raw report
//
// The elements are those of report 0x01 as enumerated by macOS: buttons 1-14 are
// Square, Cross, Circle, Triangle, L1, R1, L2, R2, Create, Options, L3, R3, PS and
// touchpad; X and Y are the left stick, Z and Rz the right stick and Rx and Ry the
// triggers, matching the controller's gamepad mapping.
//
static long getDualSenseValue(_GLFWjoystick* js, _GLFWjoyelementNS* element)
{
    const uint8_t* r = js->ns.rawReport;
    long value = element->minimum;

    pthread_mutex_lock(&js->ns.rawReportLock);
    if (element->page == kHIDPage_GenericDesktop)
    {
        switch (element->usage)
        {
            case kHIDUsage_GD_X:           value = r[2];                   break;
            case kHIDUsage_GD_Y:           value = r[3];                   break;
            case kHIDUsage_GD_Z:           value = r[4];                   break;  // right stick x
            case kHIDUsage_GD_Rz:          value = r[5];                   break;  // right stick y
            case kHIDUsage_GD_Rx:          value = r[6];                   break;  // L2
            case kHIDUsage_GD_Ry:          value = r[7];                   break;  // R2
            case kHIDUsage_GD_Hatswitch:   value = r[9] & 0x0f;            break;
        }
    }
    else if (element->page == kHIDPage_Button && element->usage >= 1 && element->usage <= 14)
    {
        // Bit masks per button usage, in order 1..14
        static const uint8_t masks[14] =
        {
            0x10, 0x20, 0x40, 0x80,  // Square, Cross, Circle, Triangle
            0x01, 0x02, 0x04, 0x08,  // L1, R1, L2, R2
            0x10, 0x20, 0x40, 0x80,  // Create, Options, L3, R3
            0x01, 0x02               // PS, touchpad
        };
        const int byte = (element->usage <= 4) ? 9 : (element->usage <= 12 ? 10 : 11);
        if (r[byte] & masks[element->usage - 1])
            value = element->minimum + 1;
    }
    pthread_mutex_unlock(&js->ns.rawReportLock);
    return value;
}

static void dualsenseReportCallback(void* context,
                                    IOReturn result,
                                    void* sender,
                                    IOHIDReportType type,
                                    uint32_t reportID,
                                    uint8_t* report,
                                    CFIndex reportLength)
{
    // Publish the report; anything but a complete DualSense report is ignored
    _GLFWjoystick* js = (_GLFWjoystick*) context;
    if (reportID != DS_REPORT_ID || reportLength != DS_REPORT_SIZE)
        return;

    pthread_mutex_lock(&js->ns.rawReportLock);
    memcpy(js->ns.rawReport, report, sizeof(js->ns.rawReport));
    pthread_mutex_unlock(&js->ns.rawReportLock);
}

// Returns the value of the specified element of the specified joystick
//
static long getElementValue(_GLFWjoystick* js, _GLFWjoyelementNS* element)
{
    IOHIDValueRef valueRef;
    long value = 0;

    if (js->ns.rawInput)
        return getDualSenseValue(js, element);

    if (js->ns.device)
    {
        if (IOHIDDeviceGetValue(js->ns.device,
                                element->native,
                                &valueRef) == kIOReturnSuccess)
        {
            value = IOHIDValueGetIntegerValue(valueRef);
        }
    }

    return value;
}

// Comparison function for matching the SDL element order
//
static CFComparisonResult compareElements(const void* fp,
                                          const void* sp,
                                          void* user)
{
    const _GLFWjoyelementNS* fe = fp;
    const _GLFWjoyelementNS* se = sp;
    if (fe->usage < se->usage)
        return kCFCompareLessThan;
    if (fe->usage > se->usage)
        return kCFCompareGreaterThan;
    if (fe->index < se->index)
        return kCFCompareLessThan;
    if (fe->index > se->index)
        return kCFCompareGreaterThan;
    return kCFCompareEqualTo;
}

// Removes the specified joystick
//
static void closeJoystick(_GLFWjoystick* js)
{
    _glfwInputJoystick(js, GLFW_DISCONNECTED);
    if (js->ns.rawInput && js->ns.device)
    {
        IOHIDDeviceRef device = js->ns.device;
        IOHIDDeviceClose(device, kIOHIDOptionsTypeNone);
        if (reportRunLoop)
        {
            // Unscheduling must happen on the run loop the device is scheduled on
            CFRetain(device);
            CFRunLoopPerformBlock(reportRunLoop, kCFRunLoopDefaultMode, ^{
                IOHIDDeviceUnscheduleFromRunLoop(device, reportRunLoop,
                                                 kCFRunLoopDefaultMode);
                CFRelease(device);
            });
            CFRunLoopWakeUp(reportRunLoop);
        }
    }

    for (int i = 0;  i < CFArrayGetCount(js->ns.axes);  i++)
        _glfw_free((void*) CFArrayGetValueAtIndex(js->ns.axes, i));
    CFRelease(js->ns.axes);

    for (int i = 0;  i < CFArrayGetCount(js->ns.buttons);  i++)
        _glfw_free((void*) CFArrayGetValueAtIndex(js->ns.buttons, i));
    CFRelease(js->ns.buttons);

    for (int i = 0;  i < CFArrayGetCount(js->ns.hats);  i++)
        _glfw_free((void*) CFArrayGetValueAtIndex(js->ns.hats, i));
    CFRelease(js->ns.hats);

    _glfwFreeJoystick(js);
}

// Callback for user-initiated joystick addition
//
static void matchCallback(void* context,
                          IOReturn result,
                          void* sender,
                          IOHIDDeviceRef device)
{
    int jid;
    char name[256];
    char guid[33];
    CFTypeRef property;
    uint32_t vendor = 0, product = 0, version = 0;
    _GLFWjoystick* js;
    CFMutableArrayRef axes, buttons, hats;

    for (jid = 0;  jid <= GLFW_JOYSTICK_LAST;  jid++)
    {
        if (_glfw.joysticks[jid].ns.device == device)
            return;
    }

    CFArrayRef elements =
        IOHIDDeviceCopyMatchingElements(device, NULL, kIOHIDOptionsTypeNone);

    // It is reportedly possible for this to fail on macOS 13 Ventura
    // if the application does not have input monitoring permissions
    if (!elements)
        return;

    axes    = CFArrayCreateMutable(NULL, 0, NULL);
    buttons = CFArrayCreateMutable(NULL, 0, NULL);
    hats    = CFArrayCreateMutable(NULL, 0, NULL);

    property = IOHIDDeviceGetProperty(device, CFSTR(kIOHIDProductKey));
    if (property)
    {
        CFStringGetCString(property,
                           name,
                           sizeof(name),
                           kCFStringEncodingUTF8);
    }
    else
        strncpy(name, "Unknown", sizeof(name));

    property = IOHIDDeviceGetProperty(device, CFSTR(kIOHIDVendorIDKey));
    if (property)
        CFNumberGetValue(property, kCFNumberSInt32Type, &vendor);

    property = IOHIDDeviceGetProperty(device, CFSTR(kIOHIDProductIDKey));
    if (property)
        CFNumberGetValue(property, kCFNumberSInt32Type, &product);

    property = IOHIDDeviceGetProperty(device, CFSTR(kIOHIDVersionNumberKey));
    if (property)
        CFNumberGetValue(property, kCFNumberSInt32Type, &version);

    // Generate a joystick GUID that matches the SDL 2.0.5+ one
    if (vendor && product)
    {
        sprintf(guid, "03000000%02x%02x0000%02x%02x0000%02x%02x0000",
                (uint8_t) vendor, (uint8_t) (vendor >> 8),
                (uint8_t) product, (uint8_t) (product >> 8),
                (uint8_t) version, (uint8_t) (version >> 8));
    }
    else
    {
        sprintf(guid, "05000000%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x%02x00",
                name[0], name[1], name[2], name[3],
                name[4], name[5], name[6], name[7],
                name[8], name[9], name[10]);
    }

    for (CFIndex i = 0;  i < CFArrayGetCount(elements);  i++)
    {
        IOHIDElementRef native = (IOHIDElementRef)
            CFArrayGetValueAtIndex(elements, i);
        if (CFGetTypeID(native) != IOHIDElementGetTypeID())
            continue;

        const IOHIDElementType type = IOHIDElementGetType(native);
        if ((type != kIOHIDElementTypeInput_Axis) &&
            (type != kIOHIDElementTypeInput_Button) &&
            (type != kIOHIDElementTypeInput_Misc))
        {
            continue;
        }

        CFMutableArrayRef target = NULL;

        const uint32_t usage = IOHIDElementGetUsage(native);
        const uint32_t page = IOHIDElementGetUsagePage(native);
        if (page == kHIDPage_GenericDesktop)
        {
            switch (usage)
            {
                case kHIDUsage_GD_X:
                case kHIDUsage_GD_Y:
                case kHIDUsage_GD_Z:
                case kHIDUsage_GD_Rx:
                case kHIDUsage_GD_Ry:
                case kHIDUsage_GD_Rz:
                case kHIDUsage_GD_Slider:
                case kHIDUsage_GD_Dial:
                case kHIDUsage_GD_Wheel:
                    target = axes;
                    break;
                case kHIDUsage_GD_Hatswitch:
                    target = hats;
                    break;
                case kHIDUsage_GD_DPadUp:
                case kHIDUsage_GD_DPadRight:
                case kHIDUsage_GD_DPadDown:
                case kHIDUsage_GD_DPadLeft:
                case kHIDUsage_GD_SystemMainMenu:
                case kHIDUsage_GD_Select:
                case kHIDUsage_GD_Start:
                    target = buttons;
                    break;
            }
        }
        else if (page == kHIDPage_Simulation)
        {
            switch (usage)
            {
                case kHIDUsage_Sim_Accelerator:
                case kHIDUsage_Sim_Brake:
                case kHIDUsage_Sim_Throttle:
                case kHIDUsage_Sim_Rudder:
                case kHIDUsage_Sim_Steering:
                    target = axes;
                    break;
            }
        }
        else if (page == kHIDPage_Button || page == kHIDPage_Consumer)
            target = buttons;

        if (target)
        {
            _GLFWjoyelementNS* element = _glfw_calloc(1, sizeof(_GLFWjoyelementNS));
            element->native  = native;
            element->page    = page;
            element->usage   = usage;
            element->index   = (int) CFArrayGetCount(target);
            element->minimum = IOHIDElementGetLogicalMin(native);
            element->maximum = IOHIDElementGetLogicalMax(native);
            CFArrayAppendValue(target, element);
        }
    }

    CFRelease(elements);

    CFArraySortValues(axes, CFRangeMake(0, CFArrayGetCount(axes)),
                      compareElements, NULL);
    CFArraySortValues(buttons, CFRangeMake(0, CFArrayGetCount(buttons)),
                      compareElements, NULL);
    CFArraySortValues(hats, CFRangeMake(0, CFArrayGetCount(hats)),
                      compareElements, NULL);

    js = _glfwAllocJoystick(name, guid,
                            (int) CFArrayGetCount(axes),
                            (int) CFArrayGetCount(buttons),
                            (int) CFArrayGetCount(hats));

    js->ns.device  = device;
    js->ns.axes    = axes;
    js->ns.buttons = buttons;
    js->ns.hats    = hats;

    // A DualSense over Bluetooth needs its raw input report (see above)
    property = IOHIDDeviceGetProperty(device, CFSTR(kIOHIDTransportKey));
    if (vendor == DS_VENDOR && product == DS_PRODUCT && property &&
        CFGetTypeID(property) == CFStringGetTypeID() &&
        CFStringCompare((CFStringRef) property, CFSTR("Bluetooth"), 0) == kCFCompareEqualTo)
    {
        if (startReportThread() &&
            IOHIDDeviceOpen(device, kIOHIDOptionsTypeNone) == kIOReturnSuccess)
        {
            if (!js->ns.rawReportLockInit)
            {
                pthread_mutex_init(&js->ns.rawReportLock, NULL);
                js->ns.rawReportLockInit = GLFW_TRUE;
            }
            IOHIDDeviceRegisterInputReportCallback(device,
                                                   js->ns.rawReportInput,
                                                   sizeof(js->ns.rawReportInput),
                                                   dualsenseReportCallback,
                                                   js);
            IOHIDDeviceScheduleWithRunLoop(device,
                                           reportRunLoop,
                                           kCFRunLoopDefaultMode);
            js->ns.rawInput = GLFW_TRUE;
        }
    }

    _glfwInputJoystick(js, GLFW_CONNECTED);
}

// Callback for user-initiated joystick removal
//
static void removeCallback(void* context,
                           IOReturn result,
                           void* sender,
                           IOHIDDeviceRef device)
{
    for (int jid = 0;  jid <= GLFW_JOYSTICK_LAST;  jid++)
    {
        if (_glfw.joysticks[jid].connected && _glfw.joysticks[jid].ns.device == device)
        {
            closeJoystick(&_glfw.joysticks[jid]);
            break;
        }
    }
}


//////////////////////////////////////////////////////////////////////////
//////                       GLFW platform API                      //////
//////////////////////////////////////////////////////////////////////////

GLFWbool _glfwInitJoysticksCocoa(void)
{
    CFMutableArrayRef matching;
    const long usages[] =
    {
        kHIDUsage_GD_Joystick,
        kHIDUsage_GD_GamePad,
        kHIDUsage_GD_MultiAxisController
    };

    _glfw.ns.hidManager = IOHIDManagerCreate(kCFAllocatorDefault,
                                             kIOHIDOptionsTypeNone);

    matching = CFArrayCreateMutable(kCFAllocatorDefault,
                                    0,
                                    &kCFTypeArrayCallBacks);
    if (!matching)
    {
        _glfwInputError(GLFW_PLATFORM_ERROR, "Cocoa: Failed to create array");
        return GLFW_FALSE;
    }

    for (size_t i = 0;  i < sizeof(usages) / sizeof(long);  i++)
    {
        const long page = kHIDPage_GenericDesktop;

        CFMutableDictionaryRef dict =
            CFDictionaryCreateMutable(kCFAllocatorDefault,
                                      0,
                                      &kCFTypeDictionaryKeyCallBacks,
                                      &kCFTypeDictionaryValueCallBacks);
        if (!dict)
            continue;

        CFNumberRef pageRef = CFNumberCreate(kCFAllocatorDefault,
                                             kCFNumberLongType,
                                             &page);
        CFNumberRef usageRef = CFNumberCreate(kCFAllocatorDefault,
                                              kCFNumberLongType,
                                              &usages[i]);
        if (pageRef && usageRef)
        {
            CFDictionarySetValue(dict,
                                 CFSTR(kIOHIDDeviceUsagePageKey),
                                 pageRef);
            CFDictionarySetValue(dict,
                                 CFSTR(kIOHIDDeviceUsageKey),
                                 usageRef);
            CFArrayAppendValue(matching, dict);
        }

        if (pageRef)
            CFRelease(pageRef);
        if (usageRef)
            CFRelease(usageRef);

        CFRelease(dict);
    }

    IOHIDManagerSetDeviceMatchingMultiple(_glfw.ns.hidManager, matching);
    CFRelease(matching);

    IOHIDManagerRegisterDeviceMatchingCallback(_glfw.ns.hidManager,
                                               &matchCallback, NULL);
    IOHIDManagerRegisterDeviceRemovalCallback(_glfw.ns.hidManager,
                                              &removeCallback, NULL);
    IOHIDManagerScheduleWithRunLoop(_glfw.ns.hidManager,
                                    CFRunLoopGetMain(),
                                    kCFRunLoopDefaultMode);
    IOHIDManagerOpen(_glfw.ns.hidManager, kIOHIDOptionsTypeNone);

    // Execute the run loop once in order to register any initially-attached
    // joysticks
    CFRunLoopRunInMode(kCFRunLoopDefaultMode, 0, false);
    return GLFW_TRUE;
}

void _glfwTerminateJoysticksCocoa(void)
{
    for (int jid = 0;  jid <= GLFW_JOYSTICK_LAST;  jid++)
    {
        if (_glfw.joysticks[jid].connected)
            closeJoystick(&_glfw.joysticks[jid]);
    }

    stopReportThread();

    if (_glfw.ns.hidManager)
    {
        CFRelease(_glfw.ns.hidManager);
        _glfw.ns.hidManager = NULL;
    }
}


GLFWbool _glfwPollJoystickCocoa(_GLFWjoystick* js, int mode)
{
    if (mode & _GLFW_POLL_AXES)
    {
        for (CFIndex i = 0;  i < CFArrayGetCount(js->ns.axes);  i++)
        {
            _GLFWjoyelementNS* axis = (_GLFWjoyelementNS*)
                CFArrayGetValueAtIndex(js->ns.axes, i);

            const long raw = getElementValue(js, axis);
            // Perform auto calibration
            if (raw < axis->minimum)
                axis->minimum = raw;
            if (raw > axis->maximum)
                axis->maximum = raw;

            const long size = axis->maximum - axis->minimum;
            if (size == 0)
                _glfwInputJoystickAxis(js, (int) i, 0.f);
            else
            {
                const float value = (2.f * (raw - axis->minimum) / size) - 1.f;
                _glfwInputJoystickAxis(js, (int) i, value);
            }
        }
    }

    if (mode & _GLFW_POLL_BUTTONS)
    {
        for (CFIndex i = 0;  i < CFArrayGetCount(js->ns.buttons);  i++)
        {
            _GLFWjoyelementNS* button = (_GLFWjoyelementNS*)
                CFArrayGetValueAtIndex(js->ns.buttons, i);
            const char value = getElementValue(js, button) - button->minimum;
            const int state = (value > 0) ? GLFW_PRESS : GLFW_RELEASE;
            _glfwInputJoystickButton(js, (int) i, state);
        }

        for (CFIndex i = 0;  i < CFArrayGetCount(js->ns.hats);  i++)
        {
            const int states[9] =
            {
                GLFW_HAT_UP,
                GLFW_HAT_RIGHT_UP,
                GLFW_HAT_RIGHT,
                GLFW_HAT_RIGHT_DOWN,
                GLFW_HAT_DOWN,
                GLFW_HAT_LEFT_DOWN,
                GLFW_HAT_LEFT,
                GLFW_HAT_LEFT_UP,
                GLFW_HAT_CENTERED
            };

            _GLFWjoyelementNS* hat = (_GLFWjoyelementNS*)
                CFArrayGetValueAtIndex(js->ns.hats, i);
            long state = getElementValue(js, hat) - hat->minimum;
            if (state < 0 || state > 8)
                state = 8;

            _glfwInputJoystickHat(js, (int) i, states[state]);
        }
    }

    return js->connected;
}

const char* _glfwGetMappingNameCocoa(void)
{
    return "Mac OS X";
}

void _glfwUpdateGamepadGUIDCocoa(char* guid)
{
    if ((strncmp(guid + 4, "000000000000", 12) == 0) &&
        (strncmp(guid + 20, "000000000000", 12) == 0))
    {
        char original[33];
        strncpy(original, guid, sizeof(original) - 1);
        sprintf(guid, "03000000%.4s0000%.4s000000000000",
                original, original + 16);
    }
}

#endif // _GLFW_COCOA

