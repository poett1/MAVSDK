# mavsdk::System::TimesyncStatus Struct Reference
`#include: system.hpp`

----


State of the TIMESYNC estimate. 


Each TIMESYNC round trip bounds the true offset between the clocks, whatever the delays on the two legs. The estimate is the clock line that fits the round trips of the last minute with the widest margin, not the round-trip midpoint, which is off by half of any time the autopilot holds the request before stamping it (up to a whole main loop on ArduPilot). [uncertainty_ns](structmavsdk_1_1_system_1_1_timesync_status.md#structmavsdk_1_1_system_1_1_timesync_status_1aac47292abb509ae5b64165b7a36eb268) covers every line that still fits.


Local times are in the [Mavsdk](classmavsdk_1_1_mavsdk.md) instance's local time base: std::chrono::steady_clock, unless a steady time source was passed to the [Mavsdk](classmavsdk_1_1_mavsdk.md) constructor. 


## Data Fields


bool [valid](#structmavsdk_1_1_system_1_1_timesync_status_1a2091defe6b58c364a3beff49ab551a9d) {false} - Enough round trips for an estimate.

int64_t [local_time_ns](#structmavsdk_1_1_system_1_1_timesync_status_1a0d276e3bbe4fcf7441966239ec4f1127) {0} - Local time the offset refers to (when the newest reply was received), in ns.

int64_t [offset_ns](#structmavsdk_1_1_system_1_1_timesync_status_1aa2ea9343ef8b1d5acaf10ffb6fbc0cf9) {0} - [Autopilot](namespacemavsdk.md#namespacemavsdk_1aba05635d1785223a4d7b457ae0407297) minus local time at local_time_ns, in ns.

double [drift_ppm](#structmavsdk_1_1_system_1_1_timesync_status_1a0fb949e5ca14ef0b2704a1c2d045d369) {0.0} - How much faster the autopilot clock runs, in ppm.

int64_t [uncertainty_ns](#structmavsdk_1_1_system_1_1_timesync_status_1aac47292abb509ae5b64165b7a36eb268) {0} - Farthest the true offset can be, at local_time_ns.

uint32_t [exchanges](#structmavsdk_1_1_system_1_1_timesync_status_1a20c53ffabd37a5d9ebf330253e08bb30) {0} - Round trips the estimate is based on.


## Field Documentation


### valid {#structmavsdk_1_1_system_1_1_timesync_status_1a2091defe6b58c364a3beff49ab551a9d}

```cpp
bool mavsdk::System::TimesyncStatus::valid {false}
```


Enough round trips for an estimate.


### local_time_ns {#structmavsdk_1_1_system_1_1_timesync_status_1a0d276e3bbe4fcf7441966239ec4f1127}

```cpp
int64_t mavsdk::System::TimesyncStatus::local_time_ns {0}
```


Local time the offset refers to (when the newest reply was received), in ns.


### offset_ns {#structmavsdk_1_1_system_1_1_timesync_status_1aa2ea9343ef8b1d5acaf10ffb6fbc0cf9}

```cpp
int64_t mavsdk::System::TimesyncStatus::offset_ns {0}
```


[Autopilot](namespacemavsdk.md#namespacemavsdk_1aba05635d1785223a4d7b457ae0407297) minus local time at local_time_ns, in ns.


### drift_ppm {#structmavsdk_1_1_system_1_1_timesync_status_1a0fb949e5ca14ef0b2704a1c2d045d369}

```cpp
double mavsdk::System::TimesyncStatus::drift_ppm {0.0}
```


How much faster the autopilot clock runs, in ppm.


### uncertainty_ns {#structmavsdk_1_1_system_1_1_timesync_status_1aac47292abb509ae5b64165b7a36eb268}

```cpp
int64_t mavsdk::System::TimesyncStatus::uncertainty_ns {0}
```


Farthest the true offset can be, at local_time_ns.


### exchanges {#structmavsdk_1_1_system_1_1_timesync_status_1a20c53ffabd37a5d9ebf330253e08bb30}

```cpp
uint32_t mavsdk::System::TimesyncStatus::exchanges {0}
```


Round trips the estimate is based on.

