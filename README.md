# Arduino Library for WaveShare HMMD and HLK-LD2420 24GHz mmWave Sensor

This 3.3V WaveShare HMMD module (actually a Hi-Link HLK-LD2420) looks exactly the same as the other LD2410x mmWave modules, but it has a slightly different communications protocol. The LD2410x libraries will not work with the LD2420.

<img height="300" alt="LD2420 Boards" src="images/ld2420-boards.jpg" />

The WaveShare Wiki describes everything, including a nice Windows application for configuration (ICLM_XenD101MM01_HP02Tool.exe), which was written by the S3KM1110 mmWave chip manufacturer, ICLEGEND. \
https://www.waveshare.com/wiki/HMMD_mmWave_Sensor

I found just one github library for this Waveshare (LD2420) module, and I had some problems with it, so I wrote my own.


> [!TIP]
> In fact, there is no need to use this library for configuring the module, just use the WaveShare Windows application. Use this library only if you don't have a USB-to-TTL adapter, or for polling the radar reports, or just for experimentation.

> [!CAUTION]
> If you use the Waveshare Windows application, _always_ use the WaveShare USB-to-TTL adapter because this provides the necessary 3.3V for the sensor board. THE BOARD WILL NOT RUN ON 5V! \
> Most other USB-to-TTL adapters provide VCC at 5V, directly from the USB power, even if they are the 3.3V versions! \
> **BANG!!** \
> I made a suitable USB-TTL adapter from an FTDI TTL-232R-3V3 with a 3.3V regulator to provide the 3.3V for the WaveShare board.



## Installing the Library

Download the latest ZIP file with green button on this library's Github screen, "<> Code / Download Zip". This downloads a file called "HMMDmmWave-main.zip" into your Downloads directory.

**To install the ZIP file with the Arduino IDE**

Select menu item "Sketch / Include Library > Add ZIP Library...". This opens the "Select ZIP File" window. Open the Downloads directory and choose the "HMMDmmWave-main.zip" file you just downloaded. You should see a "Successfully installed library" message. \
To open the example sketch, select menu item "File > Examples" and scroll down beyond "Examples from Custom Libraries" and choose the "HMMDmmWave > HMMDmmWave-Example1" entry. This opens the "HMMDmmWave-Example1.ino" example sketch in a new Arduino IDE window.

_<what about uninstalling the library? that's what I want to know - ed>_


## Class Reference

This provides an overview of the library. For details of each method, refer to the comments in the source code, [src/HMMDmmWave.h](src/HMMDmmWave.h).

The library is in a single include file, not separate `.h` and `.cpp` files. This is fine if you want to access the class from a single source file, which is the usual case. If you need to access it from more than one source file, then move the code into a `.cpp` file.

```cpp
class HMMDmmWave
{
public:
    // Data returned by radar report message
    struct RadarData
    {
        bool targetDetected;
        uint distanceToTarget;
        uint distanceGateEnergy[16];
    };

    // Operating Modes
    enum Mode : uint
    {
        Normal = 0x64,      // Normal mode, outputs text "Range <n>\r\nON|OFF\r\n"
        Debug = 0x00,       // Debug mode, outputs undocumented data
        Report = 0x04       // Report mode, outputs binary RadarData structures
    };

    bool begin(Stream* stream);
    bool setMode(Mode mode);
    bool enableConfigurationCommands();
    bool disableConfigurationCommands();
    bool getFirmwareVersion(char* fwVersion /*6 chars + NUL*/);
    bool getSerialNumber(char* serialNumber /*8 chars + NUL*/);
    bool setSerialNumber(const char* serialNumber /*8 chars*/);
    bool getDeviceId(ulong* deviceId);
    bool receive(RadarData* data = NULL);
    //bool receiveDebugFrame(Stream* stream, byte* buf, uint bufLength, uint* frameLength);

    #ifdef HMMD_ENABLE_CONFIG

    // Configuration Parameter Numbers, for read/writeParameter();
    enum Param : uint
    {
        // Integer values
        DetectionDistanceMin = 0,
        DetectionDistanceMax = 1,
        TargetActiveFrames = 2,
        TargetInactiveFrames = 3,
        UnoccupiedDelay = 4,
        // Float values (decibels) are stored as integer energy values,
        // see logToFloat() and floatToLog()
        TriggerThreshold = 0x10,    // 16 x 32-bit integer log values, 0x10 .. 0x1F
        HoldThreshold = 0x20        // 16 x 32-bit integer log values, 0x20 .. 0x3F
    };
    bool readParameter(Param param, ulong* data);
    bool writeParameter(Param param, ulong data);

    // The TriggerThreshold and HoldThreshold parameters are floating point 
    // values (decibels), but are stored as 32-bit energy values, so they must
    // be converted to/from this format with these methods
    float logToFloat(ulong data) { return data == 0 ? 0.0f : log10f((float)data) * 10.0f; }
    ulong floatToLog(float f)    { return (ulong)(powf(10.0f, f / 10.0f) + 0.5f); }

    #ifdef DEBUG
    bool printParameters();
    bool printIntParam(Param param, const char* name);
    bool printFloatParam(Param param, const char* name);
    void dump(const byte* pb, uint len);
    #endif

    #endif // #ifdef HMMD_ENABLE_CONFIG
};
```


## Example Sketch

The example sketch uses two serial ports. `Serial` for the Serial Monitor output, and `Serial1` for communicating with the mmWave sensor. It shows how to define `Serial1` for several different MCUs.

For MCUs running at less than 120MHz, `Serial1` must be `HardwareSerial` (or `Uart`), because `SoftwareSerial` will not run reliably at 115200 baud. 

`setup()` initialises the sensor and displays some information from the sensor.

`loop()` polls for radar report messages and displays them on the Serial Monitor. If you are using PuTTy, or a Serial Monitor which supports '\r' (carriage return WITHOUT linefeed), then you will get a nice non-scrolling display. With the Arduino Serial Monitor you will see a scrolling display because it does not support '\r', or any escape sequences.

<img alt="PuTTY Display" src="images/example-sketch-on-putty-small.jpg" />


## References

**WaveShare Wiki for HMMD mmWave Sensor** \
https://www.waveshare.com/wiki/HMMD_mmWave_Sensor

**Other _mumanchu_ mmWave Sensor Libraries**

For HLK-LD2410C and HLK-LD2410B 24GHz mmWave Sensors \
https://github.com/mumanchu/LD2410mmWave

For Seeed Studio MR24HPC1 25GHz mmWave Sensor \
https://github.com/mumanchu/MR24HPC1mmWave

For the HLK-LD2410S \
https://github.com/mumanchu/LD2410SmmWave


## Revision History

| Date       | Version  | Notes        |
|:---------- |:---------| :----------- |
| 2026.11.18 | 0.0.0    | Preliminary  |


<br/>


## Joke of the Week 

Did you sleep well?

_Yes, I slept like a baby._

_I woke up ten times in the night screaming for mummy and wet the bed twice._

