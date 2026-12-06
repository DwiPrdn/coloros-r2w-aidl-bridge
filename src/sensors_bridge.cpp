#include <android/binder_ibinder.h>
#include <android/binder_parcel.h>
#include <android/binder_status.h>
#include <android/log.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <linux/futex.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#define LOG_TAG "SensorsAidlBridge"
#include "bridge_log.h"

// Platform LL-NDK libbinder_ndk symbols
extern "C" {
binder_status_t AServiceManager_addService(AIBinder* binder, const char* instance);
bool ABinderProcess_setThreadPoolMaxThreadCount(uint32_t numThreads);
void ABinderProcess_startThreadPool(void);
void ABinderProcess_joinThreadPool(void);
void AIBinder_markVintfStability(AIBinder* binder);
}

// ============================================================================
// Standard AOSP 64-bit hardware/sensors.h ABI (verified against libsensorservice.so
// and sensors.mediatek.V2.0.so)
// ============================================================================

struct hw_module_t;
struct hw_device_t;

typedef struct hw_module_methods_t {
    int (*open)(const struct hw_module_t* module, const char* id, struct hw_device_t** device);
} hw_module_methods_t;

typedef struct hw_module_t {
    uint32_t tag;
    uint16_t module_api_version;
    uint16_t hal_api_version;
    const char* id;
    const char* name;
    const char* author;
    struct hw_module_methods_t* methods;
    void* dso;
    uint64_t reserved[32 - 7];
} hw_module_t;

typedef struct hw_device_t {
    uint32_t tag;
    uint32_t version;
    struct hw_module_t* module;
    uint64_t reserved[12];
    int (*close)(struct hw_device_t* device);
} hw_device_t;

struct sensor_t {
    const char* name;
    const char* vendor;
    int version;
    int handle;
    int type;
    float maxRange;
    float resolution;
    float power;
    int32_t minDelay;
    uint32_t fifoReservedEventCount;
    uint32_t fifoMaxEventCount;
    const char* stringType;
    const char* requiredPermission;
    int64_t maxDelay;               // 0x48 (long in AOSP LP64 hardware/sensors.h)
    uint64_t flags;                 // 0x50 (unsigned long in AOSP LP64 hardware/sensors.h)
    void* reserved[2];              // 0x58..0x67
};
static_assert(sizeof(sensor_t) == 0x68, "sensor_t must be 104 bytes on arm64");
static_assert(offsetof(sensor_t, maxDelay) == 0x48, "maxDelay at 0x48");
static_assert(offsetof(sensor_t, flags) == 0x50, "flags at 0x50");

struct sensors_vec_t {
    union {
        float v[3];
        struct {
            float x;
            float y;
            float z;
        };
        struct {
            float azimuth;
            float pitch;
            float roll;
        };
    };
    int8_t status;
    uint8_t reserved[3];
};

struct uncalibrated_event_t {
    union {
        float uncalib[3];
        struct {
            float x_uncalib;
            float y_uncalib;
            float z_uncalib;
        };
    };
    union {
        float bias[3];
        struct {
            float x_bias;
            float y_bias;
            float z_bias;
        };
    };
};

struct heart_rate_event_t {
    float bpm;
    int8_t status;
};

struct meta_data_event_t {
    int32_t what;
    int32_t sensor;
};

struct dynamic_sensor_meta_event_t {
    int32_t connected;
    int32_t handle;
    const struct sensor_t* sensor;
    uint8_t uuid[16];
};

struct additional_info_event_t {
    int32_t type;
    int32_t serial;
    union {
        int32_t data_int32[14];
        float data_float[14];
    };
};

struct head_tracker_event_t {
    float rx;
    float ry;
    float rz;
    float vx;
    float vy;
    float vz;
    int32_t discontinuity_count;
};

struct limited_axes_imu_event_t {
    float x;
    float y;
    float z;
    float x_supported;
    float y_supported;
    float z_supported;
};

struct limited_axes_imu_uncalibrated_event_t {
    float x_uncalib;
    float y_uncalib;
    float z_uncalib;
    float x_bias;
    float y_bias;
    float z_bias;
    float x_supported;
    float y_supported;
    float z_supported;
};

struct heading_event_t {
    float heading;
    float accuracy;
};

struct sensors_event_t {
    int32_t version;
    int32_t sensor;
    int32_t type;
    int32_t reserved0;
    int64_t timestamp;
    union {
        float data[16];
        sensors_vec_t acceleration;
        sensors_vec_t magnetic;
        sensors_vec_t orientation;
        sensors_vec_t gyro;
        float temperature;
        float distance;
        float light;
        float pressure;
        float relative_humidity;
        uncalibrated_event_t uncalibrated_gyro;
        uncalibrated_event_t uncalibrated_magnetic;
        uncalibrated_event_t uncalibrated_accelerometer;
        heart_rate_event_t heart_rate;
        meta_data_event_t meta_data;
        dynamic_sensor_meta_event_t dynamic_sensor_meta;
        additional_info_event_t additional_info;
        head_tracker_event_t head_tracker;
        limited_axes_imu_event_t limited_axes_imu;
        limited_axes_imu_uncalibrated_event_t limited_axes_imu_uncalibrated;
        heading_event_t heading;
        struct {
            uint64_t step_counter;
        } u64;
    };
    uint32_t flags;
    uint32_t reserved1[3];
};
static_assert(sizeof(sensors_event_t) == 104, "sensors_event_t must be 104 bytes");
static_assert(offsetof(sensors_event_t, timestamp) == 0x10, "timestamp at 0x10");
static_assert(offsetof(sensors_event_t, data) == 0x18, "data at 0x18");

struct sensors_module_t {
    struct hw_module_t common;
    int (*get_sensors_list)(struct sensors_module_t* module, struct sensor_t const** list);
    int (*set_operation_mode)(unsigned int mode);
};

struct sensors_poll_device_1_t {
    struct hw_device_t common;
    int (*activate)(struct sensors_poll_device_1_t* dev, int sensor_handle, int enabled);
    int (*setDelay)(struct sensors_poll_device_1_t* dev, int sensor_handle, int64_t sampling_period_ns);
    int (*poll)(struct sensors_poll_device_1_t* dev, sensors_event_t* data, int count);
    int (*batch)(struct sensors_poll_device_1_t* dev, int sensor_handle, int flags,
                 int64_t sampling_period_ns, int64_t max_report_latency_ns);
    int (*flush)(struct sensors_poll_device_1_t* dev, int sensor_handle);
    int (*inject_sensor_data)(struct sensors_poll_device_1_t* dev, const sensors_event_t* data);
    int (*register_direct_channel)(struct sensors_poll_device_1_t* dev, const void* mem, int channel_handle);
    int (*config_direct_report)(struct sensors_poll_device_1_t* dev, int sensor_handle, int channel_handle,
                                const void* config);
    void (*reserved_procs[5])(void);
};

// ============================================================================
// AIDL V3 android.hardware.sensors.ISensors & FMQ Event Wire Layout
// Verified byte-for-byte against libsensorservice.so, sensors-V3-ndk.so,
// fmq-V1-ndk.so, common-V2-ndk.so, and libfmq.so.
// ============================================================================

static constexpr const char* kISensorsDescriptor = "android.hardware.sensors.ISensors";
static constexpr const char* kISensorsInstance = "android.hardware.sensors.ISensors/default";
static constexpr int32_t kAidlSensorsVersion = 3;
static constexpr const char* kAidlSensorsHash = "b051523be857524c99057b69f253a7d0bd295400";

static constexpr transaction_code_t kTxActivate = 1;
static constexpr transaction_code_t kTxBatch = 2;
static constexpr transaction_code_t kTxConfigDirectReport = 3;
static constexpr transaction_code_t kTxFlush = 4;
static constexpr transaction_code_t kTxGetSensorsList = 5;
static constexpr transaction_code_t kTxInitialize = 6;
static constexpr transaction_code_t kTxInjectSensorData = 7;
static constexpr transaction_code_t kTxRegisterDirectChannel = 8;
static constexpr transaction_code_t kTxSetOperationMode = 9;
static constexpr transaction_code_t kTxUnregisterDirectChannel = 10;
static constexpr transaction_code_t kTxGetInterfaceVersion = 16777215;
static constexpr transaction_code_t kTxGetInterfaceHash = 16777214;

// ISensors AIDL service-specific error constants (hardware/interfaces/sensors/aidl)
static constexpr int32_t kErrBadValue = -22;  // -EINVAL

// EventFlag bits (verified in libsensorservice.so 0x442d0 & libfmq.so 0x4130)
static constexpr uint32_t kEventQueueReadAndProcess = 1u << 0;  // 0x1
static constexpr uint32_t kWakeLockDataWritten      = 1u << 0;  // 0x1

// Sensor types & flags
static constexpr int32_t kSensorTypeMetaData = 0;
static constexpr int32_t kSensorTypeProximity = 8;
static constexpr int32_t kSensorTypeTiltDetector = 22;
static constexpr int32_t kSensorTypeXiaomiPickupWakeup = 33171036;
static constexpr int32_t kSensorTypeOplusProxPriority = 33171066;  // 0x01fa267a
static constexpr int32_t kVirtualProxPriorityHandle = 0x7001;
static constexpr uint32_t kSensorFlagWakeUp = 1u << 0;
static constexpr uint32_t kReportingModeMask = 0xEu;
static constexpr uint32_t kReportingModeOnChange = 1u << 1;  // 2
static constexpr uint32_t kReportingModeOneShot = 2u << 1;   // 4

// Exact 96-byte aidl::android::hardware::sensors::Event layout in FMQ ringbuffer
// Verified byte-for-byte from libsensorservice.so convertToSensorEvent (0x6a150..0x6a76c)
enum AidlPayloadTag : uint8_t {
    kTagVec3               = 0,
    kTagVec4               = 1,
    kTagUncal              = 2,
    kTagMeta               = 3,
    kTagScalar             = 4,
    kTagStepCount          = 5,
    kTagHeartRate          = 6,
    kTagPose6Dof           = 7,
    kTagDynamic            = 8,
    kTagAdditional         = 9,
    kTagData               = 10,
    kTagHeadTracker        = 11,
    kTagLimitedAxesImu     = 12,
    kTagLimitedAxesImuUncal= 13,
    kTagHeading            = 14,
};

struct alignas(8) AidlVec3 {
    float x, y, z;
    int8_t status;
};
struct alignas(8) AidlVec4 {
    float x, y, z, w;
};
struct alignas(8) AidlUncal {
    float x, y, z, xBias, yBias, zBias;
};
struct alignas(8) AidlMetaData {
    int32_t what;
};
struct alignas(8) AidlHeartRate {
    float bpm;
    int8_t status;
};
struct alignas(8) AidlDynamicSensorInfo {
    uint8_t connected;
    int32_t sensorHandle;
    uint8_t uuid[16];
};
struct alignas(8) AidlAdditionalInfo {
    int32_t type;
    int32_t serial;
    uint8_t payloadTag;  // 0 = dataInt32[14], 1 = dataFloat[14] (union starts at +0x0c relative to AdditionalInfo!)
    uint8_t pad[3];
    union {
        int32_t dataInt32[14];
        float dataFloat[14];
    };
};
struct alignas(8) AidlHeadTracker {
    float rx, ry, rz, vx, vy, vz;
    int32_t discontinuityCount;
};
struct alignas(8) AidlLimitedAxesImu {
    float x, y, z, xSupported, ySupported, zSupported;
};
struct alignas(8) AidlLimitedAxesImuUncal {
    float x, y, z, xBias, yBias, zBias, xSupported, ySupported, zSupported;
};
struct alignas(8) AidlHeading {
    float heading;
    float accuracy;
};

struct alignas(8) AidlSensorEvent {
    int64_t timestamp;       // 0x00
    int32_t sensorHandle;    // 0x08
    int32_t sensorType;      // 0x0c
    uint8_t payloadTag;      // 0x10
    uint8_t pad0[7];         // 0x11..0x17
    union {                  // 0x18..0x5f (72 bytes, AdditionalInfo reaches 0x5b)
        AidlVec3 vec3;
        AidlVec4 vec4;
        AidlUncal uncal;
        AidlMetaData meta;
        float scalar;
        uint64_t stepCount;
        AidlHeartRate heartRate;
        float pose6Dof[15];
        AidlDynamicSensorInfo dynamic;
        AidlAdditionalInfo additional;
        float data[16];
        AidlHeadTracker headTracker;
        AidlLimitedAxesImu limitedAxesImu;
        AidlLimitedAxesImuUncal limitedAxesImuUncal;
        AidlHeading heading;
        uint8_t raw[72];
    } payload;
};

static_assert(sizeof(AidlSensorEvent) == 96, "AidlSensorEvent must be exactly 96 bytes");
static_assert(offsetof(AidlSensorEvent, sensorHandle) == 0x08, "sensorHandle at 0x08");
static_assert(offsetof(AidlSensorEvent, sensorType) == 0x0c, "sensorType at 0x0c");
static_assert(offsetof(AidlSensorEvent, payloadTag) == 0x10, "payloadTag at 0x10");
static_assert(offsetof(AidlSensorEvent, payload) == 0x18, "payload at 0x18");
static_assert(offsetof(AidlSensorEvent, payload.vec3.status) == 0x24, "vec3.status at 0x24");
static_assert(offsetof(AidlSensorEvent, payload.additional.payloadTag) == 0x20, "additional.payloadTag at 0x20");
static_assert(offsetof(AidlSensorEvent, payload.additional.dataInt32) == 0x24, "additional.dataInt32 at 0x24");

// ============================================================================
// Parcel Helpers & MQDescriptor Parser
// ============================================================================

struct ParcelableWriter {
    AParcel* p;
    int32_t startPos;
    explicit ParcelableWriter(AParcel* parcel, bool writeNonNull = true) : p(parcel) {
        if (writeNonNull) {
            AParcel_writeInt32(p, 1);
        }
        startPos = AParcel_getDataPosition(p);
        AParcel_writeInt32(p, 0);
    }
    void finish() {
        int32_t endPos = AParcel_getDataPosition(p);
        AParcel_setDataPosition(p, startPos);
        AParcel_writeInt32(p, endPos - startPos);
        AParcel_setDataPosition(p, endPos);
    }
};

static void writeOkStatus(AParcel* out) {
    AStatus* st = AStatus_newOk();
    AParcel_writeStatusHeader(out, st);
    AStatus_delete(st);
}

static void writeExceptionStatus(AParcel* out, binder_exception_t ex, const char* msg) {
    AStatus* st = AStatus_fromExceptionCodeWithMessage(ex, msg);
    AParcel_writeStatusHeader(out, st);
    AStatus_delete(st);
}

static void writeServiceErrorStatus(AParcel* out, int32_t err) {
    AStatus* st = AStatus_fromServiceSpecificError(err);
    AParcel_writeStatusHeader(out, st);
    AStatus_delete(st);
}

static bool skipParcelable(const AParcel* in) {
    int32_t nonNull = 0;
    if (AParcel_readInt32(in, &nonNull) != STATUS_OK) return false;
    if (nonNull == 0) return true;
    int32_t startPos = AParcel_getDataPosition(in);
    int32_t size = 0;
    if (AParcel_readInt32(in, &size) != STATUS_OK || size < 4) return false;
    return AParcel_setDataPosition(in, startPos + size) == STATUS_OK;
}

struct GrantorDesc {
    int32_t fdIndex = 0;
    int32_t offset = 0;
    int64_t extent = 0;
};

struct MqDescriptorData {
    std::vector<GrantorDesc> grantors;
    std::vector<int> fds;  // owned dup'd fds
    std::vector<int32_t> ints;
    int32_t quantum = 0;
    int32_t flags = 0;

    void closeFds() {
        for (int fd : fds) {
            if (fd >= 0) close(fd);
        }
        fds.clear();
    }
    ~MqDescriptorData() { closeFds(); }
};

static bool readInt32ArrayVec(const AParcel* in, std::vector<int32_t>& out) {
    auto alloc = [](void* vecPtr, int32_t len, int32_t** outBuf) -> bool {
        auto* vec = static_cast<std::vector<int32_t>*>(vecPtr);
        if (len < 0) {
            vec->clear();
            *outBuf = nullptr;
            return true;
        }
        vec->resize(static_cast<size_t>(len));
        *outBuf = vec->data();
        return true;
    };
    return AParcel_readInt32Array(in, &out, alloc) == STATUS_OK;
}

static bool readMqDescriptor(const AParcel* in, MqDescriptorData& desc) {
    desc.grantors.clear();
    desc.closeFds();
    desc.ints.clear();

    int32_t nonNull = 0;
    if (AParcel_readInt32(in, &nonNull) != STATUS_OK || nonNull == 0) return false;
    int32_t startPos = AParcel_getDataPosition(in);
    int32_t mqSize = 0;
    if (AParcel_readInt32(in, &mqSize) != STATUS_OK || mqSize < 4) return false;

    // 1. GrantorDescriptor[] grantors
    int32_t gCount = 0;
    if (AParcel_readInt32(in, &gCount) != STATUS_OK || gCount < 0 || gCount > 16) return false;
    for (int32_t i = 0; i < gCount; ++i) {
        int32_t gNonNull = 0;
        if (AParcel_readInt32(in, &gNonNull) != STATUS_OK) return false;
        GrantorDesc gd{};
        if (gNonNull != 0) {
            int32_t gStart = AParcel_getDataPosition(in);
            int32_t gSize = 0;
            if (AParcel_readInt32(in, &gSize) != STATUS_OK || gSize < 4) return false;
            AParcel_readInt32(in, &gd.fdIndex);
            AParcel_readInt32(in, &gd.offset);
            AParcel_readInt64(in, &gd.extent);
            AParcel_setDataPosition(in, gStart + gSize);
        }
        desc.grantors.push_back(gd);
    }

    // 2. NativeHandle handle { ParcelFileDescriptor[] fds; int[] ints; }
    int32_t hNonNull = 0;
    if (AParcel_readInt32(in, &hNonNull) != STATUS_OK) return false;
    if (hNonNull != 0) {
        int32_t hStart = AParcel_getDataPosition(in);
        int32_t hSize = 0;
        if (AParcel_readInt32(in, &hSize) != STATUS_OK || hSize < 4) return false;

        int32_t fdCount = 0;
        if (AParcel_readInt32(in, &fdCount) != STATUS_OK || fdCount < 0 || fdCount > 16) {
            return false;
        }
        for (int32_t i = 0; i < fdCount; ++i) {
            int fd = -1;
            if (AParcel_readParcelFileDescriptor(in, &fd) != STATUS_OK) {
                return false;
            }
            desc.fds.push_back(fd);
        }
        readInt32ArrayVec(in, desc.ints);
        AParcel_setDataPosition(in, hStart + hSize);
    }

    // 3. int32 quantum, int32 flags
    AParcel_readInt32(in, &desc.quantum);
    AParcel_readInt32(in, &desc.flags);

    AParcel_setDataPosition(in, startPos + mqSize);
    return desc.grantors.size() >= 3 && !desc.fds.empty() && desc.quantum > 0;
}

// ============================================================================
// Mapped FMQ Ringbuffer (SynchronizedReadWrite, byte-offset pointers + futex)
// Verified against libsensorservice.so (0x442d0..0x4449c) & libfmq.so (0x4130)
// ============================================================================

struct MappedGrantor {
    void* mapBase = MAP_FAILED;
    size_t mapLen = 0;
    uint8_t* ptr = nullptr;
    size_t extent = 0;

    void unmap() {
        if (mapBase != MAP_FAILED && mapBase != nullptr && mapLen > 0) {
            munmap(mapBase, mapLen);
        }
        mapBase = MAP_FAILED;
        mapLen = 0;
        ptr = nullptr;
        extent = 0;
    }
};

struct MappedFmq {
    MappedGrantor gReadPtr;
    MappedGrantor gWritePtr;
    MappedGrantor gData;
    MappedGrantor gEventFlag;
    size_t quantum = 0;
    bool valid = false;

    void reset() {
        valid = false;
        gReadPtr.unmap();
        gWritePtr.unmap();
        gData.unmap();
        gEventFlag.unmap();
        quantum = 0;
    }

    ~MappedFmq() { reset(); }

    static bool mapGrantor(const MqDescriptorData& desc, size_t idx, MappedGrantor& out) {
        if (idx >= desc.grantors.size()) return false;
        const auto& g = desc.grantors[idx];
        if (g.fdIndex < 0 || static_cast<size_t>(g.fdIndex) >= desc.fds.size()) return false;
        if (g.offset < 0 || g.extent <= 0) return false;
        int fd = desc.fds[static_cast<size_t>(g.fdIndex)];
        if (fd < 0) return false;

        long pageSize = sysconf(_SC_PAGESIZE);
        if (pageSize <= 0) pageSize = 4096;
        uint64_t uoff = static_cast<uint64_t>(g.offset);
        uint64_t pageOff = uoff & ~(static_cast<uint64_t>(pageSize) - 1ULL);
        uint64_t inPage = uoff - pageOff;
        size_t len = static_cast<size_t>(inPage + static_cast<uint64_t>(g.extent));

        void* base = mmap(nullptr, len, PROT_READ | PROT_WRITE, MAP_SHARED, fd,
                          static_cast<off_t>(pageOff));
        if (base == MAP_FAILED) {
            ALOGE("FMQ mmap(idx=%zu fd=%d off=%d ext=%lld) failed: %s",
                  idx, fd, g.offset, (long long)g.extent, strerror(errno));
            return false;
        }
        out.mapBase = base;
        out.mapLen = len;
        out.ptr = static_cast<uint8_t*>(base) + inPage;
        out.extent = static_cast<size_t>(g.extent);
        return true;
    }

    bool init(const MqDescriptorData& desc, size_t expectedQuantum) {
        reset();
        if (static_cast<size_t>(desc.quantum) != expectedQuantum) {
            ALOGE("FMQ quantum mismatch: got %d expected %zu", desc.quantum, expectedQuantum);
            return false;
        }
        if (!mapGrantor(desc, 0, gReadPtr) ||
            !mapGrantor(desc, 1, gWritePtr) ||
            !mapGrantor(desc, 2, gData)) {
            reset();
            return false;
        }
        if (desc.grantors.size() >= 4 && desc.grantors[3].extent >= 4) {
            mapGrantor(desc, 3, gEventFlag);
        }
        quantum = expectedQuantum;
        valid = (gReadPtr.extent >= 8 && gWritePtr.extent >= 8 &&
                 gData.extent >= quantum && (gData.extent % quantum) == 0);
        if (!valid) {
            ALOGE("FMQ invalid extents: r=%zu w=%zu data=%zu q=%zu",
                  gReadPtr.extent, gWritePtr.extent, gData.extent, quantum);
            reset();
            return false;
        }
        ALOGI("FMQ mapped OK: quantum=%zu dataBytes=%zu capacity=%zu hasEf=%d",
              quantum, gData.extent, gData.extent / quantum, gEventFlag.ptr ? 1 : 0);
        return true;
    }

    std::atomic<uint64_t>* readPtr() const {
        return reinterpret_cast<std::atomic<uint64_t>*>(gReadPtr.ptr);
    }
    std::atomic<uint64_t>* writePtr() const {
        return reinterpret_cast<std::atomic<uint64_t>*>(gWritePtr.ptr);
    }
    std::atomic<uint32_t>* efWord() const {
        return reinterpret_cast<std::atomic<uint32_t>*>(gEventFlag.ptr);
    }

    void wakeEventFlag(uint32_t bitmask) {
        auto* ef = efWord();
        if (!ef) return;
        uint32_t old = ef->fetch_or(bitmask, std::memory_order_release);
        if ((bitmask & ~old) != 0) {
            syscall(SYS_futex, ef, FUTEX_WAKE_BITSET, INT_MAX, nullptr, nullptr, bitmask);
        }
    }

    size_t writeItems(const void* items, size_t count, uint32_t wakeBitmask) {
        if (!valid || count == 0) return 0;
        uint64_t r = readPtr()->load(std::memory_order_acquire);
        uint64_t w = writePtr()->load(std::memory_order_relaxed);
        uint64_t used = w - r;
        if (used > gData.extent || (r % quantum) != 0 || (w % quantum) != 0) {
            ALOGW("FMQ write: inconsistent pointers r=%llu w=%llu ext=%zu",
                  (unsigned long long)r, (unsigned long long)w, gData.extent);
            return 0;
        }
        size_t availItems = static_cast<size_t>((gData.extent - used) / quantum);
        size_t toWrite = std::min(count, availItems);
        if (toWrite == 0) return 0;

        const uint8_t* src = static_cast<const uint8_t*>(items);
        size_t pos = static_cast<size_t>(w % gData.extent);
        size_t totalBytes = toWrite * quantum;
        size_t firstChunk = std::min(totalBytes, gData.extent - pos);
        memcpy(gData.ptr + pos, src, firstChunk);
        if (totalBytes > firstChunk) {
            memcpy(gData.ptr, src + firstChunk, totalBytes - firstChunk);
        }
        writePtr()->store(w + totalBytes, std::memory_order_release);
        if (wakeBitmask != 0) {
            wakeEventFlag(wakeBitmask);
        }
        return toWrite;
    }

    size_t readItems(void* outItems, size_t maxCount) {
        if (!valid || maxCount == 0) return 0;
        uint64_t w = writePtr()->load(std::memory_order_acquire);
        uint64_t r = readPtr()->load(std::memory_order_relaxed);
        uint64_t used = w - r;
        if (used == 0 || used > gData.extent || (r % quantum) != 0 || (w % quantum) != 0) {
            return 0;
        }
        size_t availItems = static_cast<size_t>(used / quantum);
        size_t toRead = std::min(maxCount, availItems);
        if (toRead == 0) return 0;

        uint8_t* dst = static_cast<uint8_t*>(outItems);
        size_t pos = static_cast<size_t>(r % gData.extent);
        size_t totalBytes = toRead * quantum;
        size_t firstChunk = std::min(totalBytes, gData.extent - pos);
        memcpy(dst, gData.ptr + pos, firstChunk);
        if (totalBytes > firstChunk) {
            memcpy(dst + firstChunk, gData.ptr, totalBytes - firstChunk);
        }
        readPtr()->store(r + totalBytes, std::memory_order_release);
        return toRead;
    }
};

// ============================================================================
// Event Conversion: legacy sensors_event_t -> AIDL 96-byte Event
// Every sensorType (0..42 & >= 0x10000) verified against libsensorservice.so
// convertToSensorEvent jump table (0x173c0).
// ============================================================================

static bool convertLegacyToAidlEvent(const sensors_event_t& src, AidlSensorEvent& dst) {
    memset(&dst, 0, sizeof(dst));
    dst.timestamp = src.timestamp;
    dst.sensorHandle = src.sensor;
    dst.sensorType = src.type;

    switch (src.type) {
        case 0:  // SENSOR_TYPE_META_DATA
            dst.sensorHandle = src.meta_data.sensor;
            dst.payloadTag = kTagMeta;
            dst.payload.meta.what = src.meta_data.what;
            return true;

        case 1:   // ACCELEROMETER
        case 2:   // MAGNETIC_FIELD
        case 3:   // ORIENTATION
        case 4:   // GYROSCOPE
        case 9:   // GRAVITY
        case 10:  // LINEAR_ACCELERATION
            dst.payloadTag = kTagVec3;
            dst.payload.vec3.x = src.acceleration.x;
            dst.payload.vec3.y = src.acceleration.y;
            dst.payload.vec3.z = src.acceleration.z;
            dst.payload.vec3.status = src.acceleration.status;
            return true;

        case 15:  // GAME_ROTATION_VECTOR
            dst.payloadTag = kTagVec4;
            dst.payload.vec4.x = src.data[0];
            dst.payload.vec4.y = src.data[1];
            dst.payload.vec4.z = src.data[2];
            dst.payload.vec4.w = src.data[3];
            return true;

        case 14:  // MAGNETIC_FIELD_UNCALIBRATED
        case 16:  // GYROSCOPE_UNCALIBRATED
        case 35:  // ACCELEROMETER_UNCALIBRATED
            dst.payloadTag = kTagUncal;
            dst.payload.uncal.x = src.uncalibrated_gyro.x_uncalib;
            dst.payload.uncal.y = src.uncalibrated_gyro.y_uncalib;
            dst.payload.uncal.z = src.uncalibrated_gyro.z_uncalib;
            dst.payload.uncal.xBias = src.uncalibrated_gyro.x_bias;
            dst.payload.uncal.yBias = src.uncalibrated_gyro.y_bias;
            dst.payload.uncal.zBias = src.uncalibrated_gyro.z_bias;
            return true;

        case 5:   // LIGHT
        case 6:   // PRESSURE
        case 8:   // PROXIMITY
        case 12:  // RELATIVE_HUMIDITY
        case 13:  // AMBIENT_TEMPERATURE
        case 17:  // SIGNIFICANT_MOTION
        case 18:  // STEP_DETECTOR
        case 22:  // TILT_DETECTOR
        case 23:  // WAKE_GESTURE
        case 24:  // GLANCE_GESTURE
        case 25:  // PICK_UP_GESTURE
        case 26:  // WRIST_TILT_GESTURE
        case 27:  // DEVICE_ORIENTATION
        case 29:  // STATIONARY_DETECT
        case 30:  // MOTION_DETECT
        case 31:  // HEART_BEAT
        case 34:  // LOW_LATENCY_OFFBODY_DETECT
        case 36:  // HINGE_ANGLE
            dst.payloadTag = kTagScalar;
            dst.payload.scalar = src.data[0];
            return true;

        case 19:  // STEP_COUNTER
            dst.payloadTag = kTagStepCount;
            dst.payload.stepCount = src.u64.step_counter;
            return true;

        case 21:  // HEART_RATE
            dst.payloadTag = kTagHeartRate;
            dst.payload.heartRate.bpm = src.heart_rate.bpm;
            dst.payload.heartRate.status = src.heart_rate.status;
            return true;

        case 28:  // POSE_6DOF
            dst.payloadTag = kTagPose6Dof;
            memcpy(dst.payload.pose6Dof, src.data, 15 * sizeof(float));
            return true;

        case 32:  // DYNAMIC_SENSOR_META
            dst.payloadTag = kTagDynamic;
            dst.payload.dynamic.connected = src.dynamic_sensor_meta.connected ? 1 : 0;
            dst.payload.dynamic.sensorHandle = src.dynamic_sensor_meta.handle;
            memcpy(dst.payload.dynamic.uuid, src.dynamic_sensor_meta.uuid, 16);
            return true;

        case 33:  // ADDITIONAL_INFO
            dst.payloadTag = kTagAdditional;
            dst.payload.additional.type = src.additional_info.type;
            dst.payload.additional.serial = src.additional_info.serial;
            dst.payload.additional.payloadTag = 0;  // dataInt32 (same 56 bytes as dataFloat)
            memcpy(dst.payload.additional.dataInt32, src.additional_info.data_int32,
                   14 * sizeof(int32_t));
            return true;

        case 37:  // HEAD_TRACKER
            dst.payloadTag = kTagHeadTracker;
            dst.payload.headTracker.rx = src.head_tracker.rx;
            dst.payload.headTracker.ry = src.head_tracker.ry;
            dst.payload.headTracker.rz = src.head_tracker.rz;
            dst.payload.headTracker.vx = src.head_tracker.vx;
            dst.payload.headTracker.vy = src.head_tracker.vy;
            dst.payload.headTracker.vz = src.head_tracker.vz;
            dst.payload.headTracker.discontinuityCount = src.head_tracker.discontinuity_count;
            return true;

        case 38:  // ACCELEROMETER_LIMITED_AXES
        case 39:  // GYROSCOPE_LIMITED_AXES
            dst.payloadTag = kTagLimitedAxesImu;
            dst.payload.limitedAxesImu.x = src.limited_axes_imu.x;
            dst.payload.limitedAxesImu.y = src.limited_axes_imu.y;
            dst.payload.limitedAxesImu.z = src.limited_axes_imu.z;
            dst.payload.limitedAxesImu.xSupported = src.limited_axes_imu.x_supported;
            dst.payload.limitedAxesImu.ySupported = src.limited_axes_imu.y_supported;
            dst.payload.limitedAxesImu.zSupported = src.limited_axes_imu.z_supported;
            return true;

        case 40:  // ACCELEROMETER_LIMITED_AXES_UNCALIBRATED
        case 41:  // GYROSCOPE_LIMITED_AXES_UNCALIBRATED
            dst.payloadTag = kTagLimitedAxesImuUncal;
            dst.payload.limitedAxesImuUncal.x = src.limited_axes_imu_uncalibrated.x_uncalib;
            dst.payload.limitedAxesImuUncal.y = src.limited_axes_imu_uncalibrated.y_uncalib;
            dst.payload.limitedAxesImuUncal.z = src.limited_axes_imu_uncalibrated.z_uncalib;
            dst.payload.limitedAxesImuUncal.xBias = src.limited_axes_imu_uncalibrated.x_bias;
            dst.payload.limitedAxesImuUncal.yBias = src.limited_axes_imu_uncalibrated.y_bias;
            dst.payload.limitedAxesImuUncal.zBias = src.limited_axes_imu_uncalibrated.z_bias;
            dst.payload.limitedAxesImuUncal.xSupported = src.limited_axes_imu_uncalibrated.x_supported;
            dst.payload.limitedAxesImuUncal.ySupported = src.limited_axes_imu_uncalibrated.y_supported;
            dst.payload.limitedAxesImuUncal.zSupported = src.limited_axes_imu_uncalibrated.z_supported;
            return true;

        case 42:  // HEADING
            dst.payloadTag = kTagHeading;
            dst.payload.heading.heading = src.heading.heading;
            dst.payload.heading.accuracy = src.heading.accuracy;
            return true;

        case 11:  // ROTATION_VECTOR
        case 20:  // GEOMAGNETIC_ROTATION_VECTOR
        default:  // Vendor/device-defined sensors (>= 0x10000) & legacy type 7
            dst.payloadTag = kTagData;
            memcpy(dst.payload.data, src.data, 16 * sizeof(float));
            return true;
    }
}

// ============================================================================
// Kernel WakeLock Helper (holds wake lock while wakeup events are in flight)
// ============================================================================

namespace {

static constexpr const char* kWakeLockName = "sensors_aidl_bridge";
static std::mutex gWlMutex;
static uint32_t gOutstandingWakeEvents = 0;
static bool gKernelWlHeld = false;
static int64_t gWlAcquireTimeNs = 0;

static int64_t getBoottimeNs() {
    timespec ts{};
    clock_gettime(CLOCK_BOOTTIME, &ts);
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

static void writeSysfsWakeLock(const char* path, const char* name) {
    int fd = open(path, O_WRONLY | O_CLOEXEC);
    if (fd >= 0) {
        (void)write(fd, name, strlen(name));
        close(fd);
    }
}

static void updateWakeLockLocked(int32_t delta) {
    if (delta > 0) {
        gOutstandingWakeEvents += static_cast<uint32_t>(delta);
        if (!gKernelWlHeld) {
            writeSysfsWakeLock("/sys/power/wake_lock", kWakeLockName);
            gKernelWlHeld = true;
            gWlAcquireTimeNs = getBoottimeNs();
        }
    } else if (delta < 0) {
        uint32_t dec = static_cast<uint32_t>(-delta);
        gOutstandingWakeEvents = (dec >= gOutstandingWakeEvents) ? 0 : (gOutstandingWakeEvents - dec);
        if (gOutstandingWakeEvents == 0 && gKernelWlHeld) {
            writeSysfsWakeLock("/sys/power/wake_unlock", kWakeLockName);
            gKernelWlHeld = false;
        }
    } else if (gKernelWlHeld && (getBoottimeNs() - gWlAcquireTimeNs) > 1000000000LL) {
        // Safety timeout (1s) so a dropped wakeLock ack can never leak a wakelock forever
        gOutstandingWakeEvents = 0;
        writeSysfsWakeLock("/sys/power/wake_unlock", kWakeLockName);
        gKernelWlHeld = false;
    }
}

// ============================================================================
// Global MTK HAL + Sensors List + FMQ + R2W Translation State
// ============================================================================

static sensors_module_t* gSensorsModule = nullptr;
static sensors_poll_device_1_t* gSensorsDev = nullptr;

struct CachedSensorInfo {
    int32_t handle = 0;
    std::string name;
    std::string vendor;
    int32_t version = 1;
    int32_t type = 0;
    std::string typeAsString;
    float maxRange = 0.0f;
    float resolution = 0.0f;
    float power = 0.0f;
    int32_t minDelayUs = 0;
    int32_t fifoReserved = 0;
    int32_t fifoMax = 0;
    std::string requiredPermission;
    int32_t maxDelayUs = 0;
    int32_t flags = 0;
    bool isWakeUp = false;
    bool isOneShot = false;
};

static std::vector<CachedSensorInfo> gSensorsList;
static std::unordered_map<int32_t, CachedSensorInfo> gSensorMap;

// Raise-to-Wake (R2W) translation handles (discovered dynamically from MTK HAL)
static int32_t gTiltHandle = -1;
static int32_t gPickupHandle = -1;
static bool gPickupIsOneShot = false;
static std::mutex gR2wMutex;
static bool gTiltClientActive = false;
static bool gPickupClientActive = false;
static bool gPickupHwActive = false;
static int64_t gLastR2wEmitNs = 0;

// Oplus Priority Proximity virtual sensor (type 33171066 = 0x01fa267a, handle 0x7001)
// ColorOS OplusScreenOffGestureManager requests type 33171066 (wakeUp=true) during screen-off
// and checks (values[0] != 0.0f && values[1] != 0.0f) to allow DT2W.
// CRITICAL for tanzanite (ft3519t.ko): Xiaomi's virtual_ps uses touchscreen proximity mode
// (fts_enter_proximity_mode(1)) + ultrasound audio; when proximity_mode == 1, fts_ts_suspend
// early-returns ("enter proximity suspend") and SKIPS fts_gesture_suspend(), breaking DT2W!
// Therefore oplus_prox_priority NEVER activates virtual_ps itself: it emits FAR [5.0, 5.0]
// immediately while screen is off (allowing fts_gesture_suspend + saving ultrasound battery),
// and passively mirrors real virtual_ps events only when a genuine TYPE_PROXIMITY client
// (e.g. phone call) has virtual_ps active.
static int32_t gProxHandle = -1;
static std::mutex gProxMutex;
static bool gProxClientActive = false;
static bool gProxPriorityClientActive = false;
static float gLastProxDist = 5.0f;

// Active FMQ session
static std::mutex gFmqMutex;
static MappedFmq gEventFmq;
static MappedFmq gWakeLockFmq;
static AIBinder* gSensorsCallback = nullptr;
static std::atomic<uint64_t> gSessionGen{0};
static std::atomic<bool> gPollThreadStarted{false};

static void postEventsToFmq(const std::vector<AidlSensorEvent>& events, int32_t wakeEventCount) {
    if (events.empty()) return;
    if (wakeEventCount > 0) {
        std::lock_guard<std::mutex> wl(gWlMutex);
        updateWakeLockLocked(wakeEventCount);
    }

    size_t sent = 0;
    uint64_t gen = gSessionGen.load(std::memory_order_acquire);
    for (int retry = 0; retry < 50 && sent < events.size(); ++retry) {
        {
            std::lock_guard<std::mutex> lk(gFmqMutex);
            if (gen != gSessionGen.load(std::memory_order_relaxed) || !gEventFmq.valid) {
                return;
            }
            sent += gEventFmq.writeItems(events.data() + sent, events.size() - sent,
                                         kEventQueueReadAndProcess);
        }
        if (sent < events.size()) {
            usleep(2000);  // give SensorService a moment to drain ringbuffer
        }
    }
}

static void drainWakeLockFmq() {
    int32_t counts[32];
    size_t n = 0;
    {
        std::lock_guard<std::mutex> lk(gFmqMutex);
        if (!gWakeLockFmq.valid) return;
        n = gWakeLockFmq.readItems(counts, 32);
    }
    int32_t total = 0;
    for (size_t i = 0; i < n; ++i) {
        if (counts[i] > 0) total += counts[i];
    }
    if (total > 0) {
        std::lock_guard<std::mutex> wl(gWlMutex);
        updateWakeLockLocked(-total);
    } else {
        std::lock_guard<std::mutex> wl(gWlMutex);
        updateWakeLockLocked(0);  // check timeout
    }
}

static void wakeLockReaderLoop() {
    while (true) {
        uint32_t* efPtr = nullptr;
        uint64_t gen = gSessionGen.load(std::memory_order_acquire);
        {
            std::lock_guard<std::mutex> lk(gFmqMutex);
            if (gWakeLockFmq.valid) {
                efPtr = reinterpret_cast<uint32_t*>(gWakeLockFmq.gEventFlag.ptr);
            }
        }
        drainWakeLockFmq();
        if (!efPtr) {
            usleep(100000);
            continue;
        }
        auto* ef = reinterpret_cast<std::atomic<uint32_t>*>(efPtr);
        uint32_t val = ef->fetch_and(~kWakeLockDataWritten, std::memory_order_acq_rel);
        if ((val & kWakeLockDataWritten) != 0) {
            continue;  // drain again immediately
        }
        // FUTEX_WAIT_BITSET uses an ABSOLUTE CLOCK_MONOTONIC deadline (NOT relative!).
        // Passing a relative timespec caused immediate -ETIMEDOUT and a 100% CPU busy-spin.
        // Sleep 2s when no kernel wakelock is held (0.0% idle CPU while still handling
        // session re-init cleanly), or 250ms while a wakelock is held for safety timeout.
        bool wlHeld = false;
        {
            std::lock_guard<std::mutex> wl(gWlMutex);
            wlHeld = gKernelWlHeld;
        }
        timespec deadline{};
        clock_gettime(CLOCK_MONOTONIC, &deadline);
        if (wlHeld) {
            deadline.tv_nsec += 250000000LL;
            if (deadline.tv_nsec >= 1000000000LL) {
                deadline.tv_sec += 1;
                deadline.tv_nsec -= 1000000000LL;
            }
        } else {
            deadline.tv_sec += 2;
        }
        if (gen == gSessionGen.load(std::memory_order_acquire)) {
            syscall(SYS_futex, efPtr, FUTEX_WAIT_BITSET, val, &deadline, nullptr,
                    kWakeLockDataWritten);
        }
    }
}

static void syncPickupHardwareLocked() {
    if (!gSensorsDev || gPickupHandle < 0) return;
    bool want = gPickupClientActive || gTiltClientActive;
    if (want == gPickupHwActive) return;
    if (want && gSensorsDev->batch) {
        gSensorsDev->batch(gSensorsDev, gPickupHandle, 0, 20000000LL, 0);
    }
    int ret = gSensorsDev->activate(gSensorsDev, gPickupHandle, want ? 1 : 0);
    if (ret == 0) {
        gPickupHwActive = want;
        ALOGI("R2W: pickup Wakeup (handle=%d) -> %s (tiltClient=%d pickupClient=%d)",
              gPickupHandle, want ? "ON" : "OFF", gTiltClientActive ? 1 : 0,
              gPickupClientActive ? 1 : 0);
    } else {
        ALOGW("R2W: activate(pickup=%d, %d) failed: %d", gPickupHandle, want ? 1 : 0, ret);
    }
}

static AidlSensorEvent makeProxPriorityEvent(float dist, int64_t tsNs) {
    AidlSensorEvent pev{};
    pev.timestamp = tsNs > 0 ? tsNs : getBoottimeNs();
    pev.sensorHandle = kVirtualProxPriorityHandle;
    pev.sensorType = kSensorTypeOplusProxPriority;
    pev.payloadTag = kTagData;
    pev.payload.data[0] = dist;
    pev.payload.data[1] = dist;
    return pev;
}

static void sensorPollLoop() {
    ALOGI("SensorPollThread started (tiltHandle=0x%x pickupHandle=0x%x proxHandle=0x%x)",
          gTiltHandle, gPickupHandle, gProxHandle);
    sensors_event_t rawBuf[64];
    std::vector<AidlSensorEvent> outBatch;
    outBatch.reserve(64);

    while (true) {
        if (!gSensorsDev || !gSensorsDev->poll) {
            usleep(100000);
            continue;
        }
        int n = gSensorsDev->poll(gSensorsDev, rawBuf, 64);
        if (n <= 0) {
            if (n < 0 && n != -EINTR) {
                ALOGW("sensors_poll_device::poll returned %d", n);
                usleep(50000);
            }
            continue;
        }

        outBatch.clear();
        int32_t wakeCount = 0;
        bool needRearmPickup = false;

        for (int i = 0; i < n; ++i) {
            const sensors_event_t& ev = rawBuf[i];

            // Raise-to-Wake translation:
            // ColorOS ScreenOffGestureService listens to TYPE_TILT_DETECTOR (22) and wakes
            // when values[0] == 0.0f. Xiaomi MTK pickup Wakeup (33171036) fires on device pickup.
            if (gPickupHandle >= 0 && ev.sensor == gPickupHandle && ev.type != kSensorTypeMetaData) {
                bool tiltActive = false;
                bool pickupActive = false;
                {
                    std::lock_guard<std::mutex> lk(gR2wMutex);
                    tiltActive = gTiltClientActive;
                    pickupActive = gPickupClientActive;
                    if (gPickupIsOneShot && tiltActive) {
                        gPickupHwActive = false;
                        needRearmPickup = true;
                    }
                }
                ALOGI("R2W: pickup Wakeup event type=%d val0=%.2f val1=%.2f (tiltActive=%d pickupActive=%d)",
                      ev.type, ev.data[0], ev.data[1], tiltActive ? 1 : 0, pickupActive ? 1 : 0);

                if (pickupActive) {
                    AidlSensorEvent aev{};
                    if (convertLegacyToAidlEvent(ev, aev)) {
                        outBatch.push_back(aev);
                        wakeCount++;
                    }
                }
                if (tiltActive && gTiltHandle >= 0) {
                    // Emit ColorOS wake tilt event (values[0] = 0.0f) when pickup triggers (val0 != 0)
                    // Note: Xiaomi pickup wakeup sends 1.0f (or 2.0f) on raise, 0.0f if put down.
                    int64_t nowNs = getBoottimeNs();
                    if (ev.data[0] != 0.0f && (nowNs - gLastR2wEmitNs) > 300000000LL) {
                        gLastR2wEmitNs = nowNs;
                        AidlSensorEvent tev{};
                        tev.timestamp = ev.timestamp > 0 ? ev.timestamp : nowNs;
                        tev.sensorHandle = gTiltHandle;
                        tev.sensorType = kSensorTypeTiltDetector;
                        tev.payloadTag = kTagScalar;
                        tev.payload.scalar = 0.0f;  // ColorOS R2W wake value!
                        outBatch.push_back(tev);
                        wakeCount++;
                        ALOGI("R2W: emitted TYPE_TILT_DETECTOR(handle=%d, val=0.0f) -> waking ColorOS",
                              gTiltHandle);
                    }
                }
                continue;
            }

            // Suppress raw MTK tilt(22) 1.0f events when R2W translation via pickup Wakeup is active
            if (gPickupHandle >= 0 && gTiltHandle >= 0 && ev.sensor == gTiltHandle &&
                ev.type == kSensorTypeTiltDetector) {
                continue;
            }

            // Passively mirror MTK proximity (virtual_ps) to oplus_prox_priority when both active
            if (gProxHandle >= 0 && ev.sensor == gProxHandle && ev.type != kSensorTypeMetaData) {
                float dist = ev.data[0];
                bool proxPrioActive = false;
                {
                    std::lock_guard<std::mutex> lk(gProxMutex);
                    gLastProxDist = dist;
                    proxPrioActive = gProxPriorityClientActive;
                }
                AidlSensorEvent aev{};
                if (convertLegacyToAidlEvent(ev, aev)) {
                    outBatch.push_back(aev);
                    auto it = gSensorMap.find(ev.sensor);
                    if (it != gSensorMap.end() && it->second.isWakeUp) {
                        wakeCount++;
                    }
                }
                if (proxPrioActive) {
                    outBatch.push_back(makeProxPriorityEvent(dist, ev.timestamp));
                    wakeCount++;
                    ALOGI("DT2W-Prox: mirrored active virtual_ps to oplus_prox_priority [%.1f, %.1f]",
                          dist, dist);
                }
                continue;
            }

            AidlSensorEvent aev{};
            if (convertLegacyToAidlEvent(ev, aev)) {
                outBatch.push_back(aev);
                auto it = gSensorMap.find(ev.sensor);
                if (it != gSensorMap.end() && it->second.isWakeUp && ev.type != kSensorTypeMetaData) {
                    wakeCount++;
                }
            }
        }

        if (!outBatch.empty()) {
            postEventsToFmq(outBatch, wakeCount);
        }
        if (needRearmPickup) {
            std::lock_guard<std::mutex> lk(gR2wMutex);
            syncPickupHardwareLocked();
        }
        drainWakeLockFmq();
    }
}

static bool loadMtkSensorsHal() {
    const char* path = "/vendor/lib64/hw/sensors.mediatek.V2.0.so";
    ALOGI("Loading MediaTek sensors HAL: %s", path);
    void* handle = dlopen(path, RTLD_NOW);
    if (!handle) {
        ALOGE("dlopen(%s) failed: %s", path, dlerror());
        return false;
    }
    gSensorsModule = reinterpret_cast<sensors_module_t*>(dlsym(handle, "HMI"));
    if (!gSensorsModule || !gSensorsModule->common.methods ||
        !gSensorsModule->common.methods->open || !gSensorsModule->get_sensors_list) {
        ALOGE("Invalid HMI in %s", path);
        return false;
    }
    hw_device_t* dev = nullptr;
    int err = gSensorsModule->common.methods->open(&gSensorsModule->common, "poll", &dev);
    if (err != 0 || !dev) {
        ALOGE("sensors HMI open() failed: err=%d", err);
        return false;
    }
    gSensorsDev = reinterpret_cast<sensors_poll_device_1_t*>(dev);

    const sensor_t* list = nullptr;
    int count = gSensorsModule->get_sensors_list(gSensorsModule, &list);
    if (count <= 0 || !list) {
        ALOGE("get_sensors_list() returned %d", count);
        return false;
    }

    gSensorsList.clear();
    gSensorMap.clear();
    gTiltHandle = -1;
    gPickupHandle = -1;
    gPickupIsOneShot = false;
    gProxHandle = -1;
    bool proxIsWakeUp = false;

    for (int i = 0; i < count; ++i) {
        const sensor_t& s = list[i];
        CachedSensorInfo info;
        info.handle = s.handle;
        info.name = s.name ? s.name : "";
        info.vendor = s.vendor ? s.vendor : "";
        info.version = s.version;
        info.type = s.type;
        info.typeAsString = s.stringType ? s.stringType : "";
        info.maxRange = s.maxRange;
        info.resolution = s.resolution;
        info.power = s.power;
        info.minDelayUs = s.minDelay;
        info.fifoReserved = static_cast<int32_t>(s.fifoReservedEventCount);
        info.fifoMax = static_cast<int32_t>(s.fifoMaxEventCount);
        info.requiredPermission = s.requiredPermission ? s.requiredPermission : "";
        info.maxDelayUs = s.maxDelay;
        info.flags = static_cast<int32_t>(s.flags);
        info.isWakeUp = (s.flags & kSensorFlagWakeUp) != 0;
        info.isOneShot = (s.flags & kReportingModeMask) == kReportingModeOneShot;

        if (info.type == kSensorTypeTiltDetector && gTiltHandle < 0) {
            gTiltHandle = info.handle;
            // Ensure WAKE_UP bit is exposed for ColorOS Raise-to-Wake
            info.flags |= static_cast<int32_t>(kSensorFlagWakeUp);
            info.isWakeUp = true;
        }
        if (info.type == kSensorTypeXiaomiPickupWakeup ||
            (info.name.find("pickup") != std::string::npos && info.isWakeUp)) {
            if (gPickupHandle < 0) {
                gPickupHandle = info.handle;
                gPickupIsOneShot = info.isOneShot;
            }
        }
        if (info.type == kSensorTypeProximity) {
            if (gProxHandle < 0 || (!proxIsWakeUp && info.isWakeUp)) {
                gProxHandle = info.handle;
                proxIsWakeUp = info.isWakeUp;
            }
        }

        gSensorsList.push_back(info);
        gSensorMap[info.handle] = info;
        ALOGI("  sensor[%d]: handle=0x%x type=%d flags=0x%x name='%s' strType='%s'",
              i, info.handle, info.type, info.flags, info.name.c_str(),
              info.typeAsString.c_str());
    }

    if (gProxHandle >= 0) {
        const auto& base = gSensorMap[gProxHandle];
        CachedSensorInfo vp;
        vp.handle = kVirtualProxPriorityHandle;
        vp.name = "oplus_prox_priority";
        vp.vendor = "oplus";
        vp.version = 1;
        vp.type = kSensorTypeOplusProxPriority;
        vp.typeAsString = "oplus.sensor.prox_priority";
        vp.maxRange = base.maxRange > 0.0f ? base.maxRange : 5.0f;
        vp.resolution = base.resolution > 0.0f ? base.resolution : 1.0f;
        vp.power = base.power;
        vp.minDelayUs = 0;  // on-change
        vp.fifoReserved = 0;
        vp.fifoMax = 0;
        vp.requiredPermission = "";
        vp.maxDelayUs = 0;
        vp.flags = static_cast<int32_t>(kSensorFlagWakeUp | kReportingModeOnChange);
        vp.isWakeUp = true;
        vp.isOneShot = false;
        gSensorsList.push_back(vp);
        gSensorMap[vp.handle] = vp;
        ALOGI("  sensor[virtual]: handle=0x%x type=%d flags=0x%x name='%s' backedBy=0x%x",
              vp.handle, vp.type, vp.flags, vp.name.c_str(), gProxHandle);
    }

    ALOGI("Loaded %zu sensors from MTK HAL (tilt=0x%x, pickup=0x%x oneShot=%d, prox=0x%x)",
          gSensorsList.size(), gTiltHandle, gPickupHandle, gPickupIsOneShot ? 1 : 0, gProxHandle);
    return true;
}

// ============================================================================
// ISensors AIDL V3 Binder Transaction Handler
// ============================================================================

static void writeSensorsListParcel(AParcel* out) {
    AParcel_writeInt32(out, static_cast<int32_t>(gSensorsList.size()));
    for (const auto& s : gSensorsList) {
        ParcelableWriter pw(out, true);
        AParcel_writeInt32(out, s.handle);
        AParcel_writeString(out, s.name.c_str(), static_cast<int32_t>(s.name.size()));
        AParcel_writeString(out, s.vendor.c_str(), static_cast<int32_t>(s.vendor.size()));
        AParcel_writeInt32(out, s.version);
        AParcel_writeInt32(out, s.type);
        AParcel_writeString(out, s.typeAsString.c_str(), static_cast<int32_t>(s.typeAsString.size()));
        AParcel_writeFloat(out, s.maxRange);
        AParcel_writeFloat(out, s.resolution);
        AParcel_writeFloat(out, s.power);
        AParcel_writeInt32(out, s.minDelayUs);
        AParcel_writeInt32(out, s.fifoReserved);
        AParcel_writeInt32(out, s.fifoMax);
        AParcel_writeString(out, s.requiredPermission.c_str(),
                            static_cast<int32_t>(s.requiredPermission.size()));
        AParcel_writeInt32(out, s.maxDelayUs);
        AParcel_writeInt32(out, s.flags);
        pw.finish();
    }
}

static void* onCreateSensors(void* args) { return args; }
static void onDestroySensors(void*) {}

static binder_status_t onTransactSensors(
        AIBinder*, transaction_code_t code, const AParcel* in, AParcel* out) {
    switch (code) {
        case kTxActivate: {
            int32_t handle = 0;
            bool enabled = false;
            AParcel_readInt32(in, &handle);
            AParcel_readBool(in, &enabled);

            auto it = gSensorMap.find(handle);
            if (it == gSensorMap.end()) {
                writeServiceErrorStatus(out, kErrBadValue);
                return STATUS_OK;
            }

            if (gPickupHandle >= 0 && (handle == gTiltHandle || handle == gPickupHandle)) {
                std::lock_guard<std::mutex> lk(gR2wMutex);
                if (handle == gTiltHandle) {
                    gTiltClientActive = enabled;
                    ALOGI("ISensors::activate(TILT handle=0x%x, en=%d) -> bridging via pickup 0x%x",
                          handle, enabled ? 1 : 0, gPickupHandle);
                } else {
                    gPickupClientActive = enabled;
                }
                syncPickupHardwareLocked();
                writeOkStatus(out);
                return STATUS_OK;
            }

            if (handle == kVirtualProxPriorityHandle) {
                float dist = 5.0f;
                {
                    std::lock_guard<std::mutex> lk(gProxMutex);
                    gProxPriorityClientActive = enabled;
                    dist = gProxClientActive ? gLastProxDist : 5.0f;
                }
                ALOGI("ISensors::activate(oplus_prox_priority 0x%x, en=%d) -> virtual FAR (virtual_ps untouched)",
                      handle, enabled ? 1 : 0);
                if (enabled) {
                    postEventsToFmq({makeProxPriorityEvent(dist, getBoottimeNs())}, 1);
                }
                writeOkStatus(out);
                return STATUS_OK;
            }

            if (gProxHandle >= 0 && handle == gProxHandle) {
                std::lock_guard<std::mutex> lk(gProxMutex);
                gProxClientActive = enabled;
                if (!enabled) {
                    gLastProxDist = 5.0f;
                }
                ALOGI("ISensors::activate(virtual_ps 0x%x, en=%d) -> direct MTK HAL",
                      handle, enabled ? 1 : 0);
            }

            int ret = (gSensorsDev && gSensorsDev->activate)
                              ? gSensorsDev->activate(gSensorsDev, handle, enabled ? 1 : 0)
                              : -EINVAL;
            if (ret != 0) {
                ALOGW("ISensors::activate(handle=0x%x, en=%d) failed: %d", handle, enabled ? 1 : 0, ret);
                writeServiceErrorStatus(out, kErrBadValue);
            } else {
                writeOkStatus(out);
            }
            return STATUS_OK;
        }
        case kTxBatch: {
            int32_t handle = 0;
            int64_t periodNs = 0, latencyNs = 0;
            AParcel_readInt32(in, &handle);
            AParcel_readInt64(in, &periodNs);
            AParcel_readInt64(in, &latencyNs);

            auto it = gSensorMap.find(handle);
            if (it == gSensorMap.end() || periodNs < 0 || latencyNs < 0) {
                writeServiceErrorStatus(out, kErrBadValue);
                return STATUS_OK;
            }

            if ((gPickupHandle >= 0 && handle == gTiltHandle) ||
                handle == kVirtualProxPriorityHandle) {
                writeOkStatus(out);
                return STATUS_OK;
            }

            int ret = 0;
            if (gSensorsDev && gSensorsDev->batch) {
                ret = gSensorsDev->batch(gSensorsDev, handle, 0, periodNs, latencyNs);
            } else if (gSensorsDev && gSensorsDev->setDelay) {
                ret = gSensorsDev->setDelay(gSensorsDev, handle, periodNs);
            }
            if (ret != 0) {
                ALOGW("ISensors::batch(handle=0x%x, period=%lld, lat=%lld) failed: %d",
                      handle, (long long)periodNs, (long long)latencyNs, ret);
                writeServiceErrorStatus(out, kErrBadValue);
            } else {
                writeOkStatus(out);
            }
            return STATUS_OK;
        }
        case kTxConfigDirectReport: {
            int32_t sh = 0, ch = 0, rl = 0;
            AParcel_readInt32(in, &sh);
            AParcel_readInt32(in, &ch);
            AParcel_readInt32(in, &rl);
            writeExceptionStatus(out, EX_UNSUPPORTED_OPERATION, "Direct report not supported");
            return STATUS_OK;
        }
        case kTxFlush: {
            int32_t handle = 0;
            AParcel_readInt32(in, &handle);
            auto it = gSensorMap.find(handle);
            if (it == gSensorMap.end() || it->second.isOneShot) {
                writeServiceErrorStatus(out, kErrBadValue);
                return STATUS_OK;
            }
            if ((gPickupHandle >= 0 && handle == gTiltHandle) ||
                handle == kVirtualProxPriorityHandle) {
                AidlSensorEvent mev{};
                mev.timestamp = getBoottimeNs();
                mev.sensorHandle = handle;
                mev.sensorType = kSensorTypeMetaData;
                mev.payloadTag = kTagMeta;
                mev.payload.meta.what = 1;  // META_DATA_FLUSH_COMPLETE
                postEventsToFmq({mev}, 0);
                writeOkStatus(out);
                return STATUS_OK;
            }
            int ret = (gSensorsDev && gSensorsDev->flush) ? gSensorsDev->flush(gSensorsDev, handle)
                                                          : -EINVAL;
            if (ret != 0) {
                writeServiceErrorStatus(out, kErrBadValue);
            } else {
                writeOkStatus(out);
            }
            return STATUS_OK;
        }
        case kTxGetSensorsList: {
            ALOGI("ISensors::getSensorsList() -> %zu sensors", gSensorsList.size());
            writeOkStatus(out);
            writeSensorsListParcel(out);
            return STATUS_OK;
        }
        case kTxInitialize: {
            MqDescriptorData evDesc, wlDesc;
            bool okEv = readMqDescriptor(in, evDesc);
            bool okWl = readMqDescriptor(in, wlDesc);
            AIBinder* cb = nullptr;
            AParcel_readStrongBinder(in, &cb);
            ALOGI("ISensors::initialize(okEv=%d okWl=%d cb=%p)", okEv ? 1 : 0, okWl ? 1 : 0, cb);

            if (!okEv || !okWl) {
                if (cb) AIBinder_decStrong(cb);
                writeServiceErrorStatus(out, kErrBadValue);
                return STATUS_OK;
            }

            {
                std::lock_guard<std::mutex> lk(gFmqMutex);
                gSessionGen.fetch_add(1, std::memory_order_acq_rel);
                if (gSensorsCallback) {
                    AIBinder_decStrong(gSensorsCallback);
                }
                gSensorsCallback = cb;  // transfer ref
                if (!gEventFmq.init(evDesc, sizeof(AidlSensorEvent)) ||
                    !gWakeLockFmq.init(wlDesc, sizeof(int32_t))) {
                    gEventFmq.reset();
                    gWakeLockFmq.reset();
                    writeServiceErrorStatus(out, kErrBadValue);
                    return STATUS_OK;
                }
            }

            // Reset any previously active sensors on re-init (e.g. SensorService restart)
            {
                std::lock_guard<std::mutex> lk(gR2wMutex);
                gTiltClientActive = false;
                gPickupClientActive = false;
                syncPickupHardwareLocked();
            }
            {
                std::lock_guard<std::mutex> lk(gProxMutex);
                gProxClientActive = false;
                gProxPriorityClientActive = false;
                gLastProxDist = 5.0f;
            }
            if (gSensorsDev && gSensorsDev->activate) {
                for (const auto& s : gSensorsList) {
                    if (s.handle == kVirtualProxPriorityHandle) continue;
                    gSensorsDev->activate(gSensorsDev, s.handle, 0);
                }
            }

            bool expected = false;
            if (gPollThreadStarted.compare_exchange_strong(expected, true)) {
                std::thread(sensorPollLoop).detach();
                std::thread(wakeLockReaderLoop).detach();
            }

            writeOkStatus(out);
            return STATUS_OK;
        }
        case kTxInjectSensorData: {
            skipParcelable(in);
            writeExceptionStatus(out, EX_UNSUPPORTED_OPERATION, "injectSensorData not supported");
            return STATUS_OK;
        }
        case kTxRegisterDirectChannel: {
            skipParcelable(in);
            writeExceptionStatus(out, EX_UNSUPPORTED_OPERATION, "Direct channel not supported");
            return STATUS_OK;
        }
        case kTxSetOperationMode: {
            int32_t mode = 0;
            AParcel_readInt32(in, &mode);
            if (mode == 0) {  // NORMAL
                writeOkStatus(out);
            } else {
                writeExceptionStatus(out, EX_UNSUPPORTED_OPERATION, "Only NORMAL mode supported");
            }
            return STATUS_OK;
        }
        case kTxUnregisterDirectChannel: {
            int32_t ch = 0;
            AParcel_readInt32(in, &ch);
            writeExceptionStatus(out, EX_UNSUPPORTED_OPERATION, "Direct channel not supported");
            return STATUS_OK;
        }
        case kTxGetInterfaceVersion: {
            writeOkStatus(out);
            AParcel_writeInt32(out, kAidlSensorsVersion);
            return STATUS_OK;
        }
        case kTxGetInterfaceHash: {
            writeOkStatus(out);
            AParcel_writeString(out, kAidlSensorsHash, strlen(kAidlSensorsHash));
            return STATUS_OK;
        }
        default:
            ALOGW("ISensors: unknown tx=%u", code);
            return STATUS_UNKNOWN_TRANSACTION;
    }
}

// ============================================================================
// Self-Test (verifies Event layout, FMQ ringbuffer, SensorInfo parcel, MTK HAL)
// ============================================================================

static int runSelfTest() {
    printf("[SensorsAidlBridge v3] Running self-test...\n");

    // 1. Test Event conversion for Accel, Tilt(scalar), MetaData(flush), OplusProxPriority(kTagData)
    sensors_event_t sAcc{};
    sAcc.version = sizeof(sensors_event_t);
    sAcc.sensor = 1;
    sAcc.type = 1;
    sAcc.timestamp = 123456789LL;
    sAcc.acceleration.x = 0.5f;
    sAcc.acceleration.y = -0.25f;
    sAcc.acceleration.z = 9.81f;
    sAcc.acceleration.status = 3;
    AidlSensorEvent aAcc{};
    convertLegacyToAidlEvent(sAcc, aAcc);

    sensors_event_t sMeta{};
    sMeta.type = 0;
    sMeta.meta_data.what = 1;
    sMeta.meta_data.sensor = 22;
    AidlSensorEvent aMeta{};
    convertLegacyToAidlEvent(sMeta, aMeta);

    sensors_event_t sTilt{};
    sTilt.sensor = 0x16;
    sTilt.type = 22;
    sTilt.data[0] = 0.0f;
    AidlSensorEvent aTilt{};
    convertLegacyToAidlEvent(sTilt, aTilt);

    AidlSensorEvent aProxPrio = makeProxPriorityEvent(5.0f, 999999LL);

    bool convOk = (aAcc.payloadTag == kTagVec3 && aAcc.payload.vec3.status == 3 &&
                   fabsf(aAcc.payload.vec3.z - 9.81f) < 0.001f &&
                   aMeta.payloadTag == kTagMeta && aMeta.sensorHandle == 22 &&
                   aMeta.payload.meta.what == 1 &&
                   aTilt.payloadTag == kTagScalar && aTilt.payload.scalar == 0.0f &&
                   aProxPrio.sensorHandle == kVirtualProxPriorityHandle &&
                   aProxPrio.sensorType == kSensorTypeOplusProxPriority &&
                   aProxPrio.payloadTag == kTagData &&
                   aProxPrio.payload.data[0] == 5.0f &&
                   aProxPrio.payload.data[1] == 5.0f);
    printf("  convertLegacyToAidlEvent + oplus_prox_priority: %s (sizeof(Event)=%zu)\n",
           convOk ? "OK" : "FAIL", sizeof(AidlSensorEvent));

    // 2. Test FMQ ringbuffer wrap-around with real anonymous memfd/tmpfile mmap
    char tmpPath[] = "/data/local/tmp/sensors_fmq_test_XXXXXX";
    int fd = mkstemp(tmpPath);
    bool fmqOk = false;
    if (fd >= 0) {
        unlink(tmpPath);
        const size_t cap = 4;  // 4 * 96 = 384 bytes
        const size_t dataExt = cap * sizeof(AidlSensorEvent);
        const size_t totalSz = 4096;
        if (ftruncate(fd, totalSz) == 0) {
            MqDescriptorData desc;
            desc.grantors.push_back({0, 0, 8});                       // readPtr
            desc.grantors.push_back({0, 8, 8});                       // writePtr
            desc.grantors.push_back({0, 64, (int64_t)dataExt});       // data
            desc.grantors.push_back({0, 64 + (int32_t)dataExt, 4});   // eventFlag
            desc.fds.push_back(dup(fd));
            desc.quantum = sizeof(AidlSensorEvent);

            MappedFmq fmq;
            if (fmq.init(desc, sizeof(AidlSensorEvent))) {
                AidlSensorEvent w3[3]{}, r3[3]{};
                for (int i = 0; i < 3; ++i) {
                    w3[i].timestamp = 1000 + i;
                    w3[i].sensorHandle = i + 1;
                }
                size_t n1 = fmq.writeItems(w3, 3, kEventQueueReadAndProcess);
                size_t n2 = fmq.readItems(r3, 2);
                // Write 3 more (wraps around 4-slot ring!)
                AidlSensorEvent wWrap[3]{};
                for (int i = 0; i < 3; ++i) {
                    wWrap[i].timestamp = 2000 + i;
                    wWrap[i].sensorHandle = 10 + i;
                }
                size_t n3 = fmq.writeItems(wWrap, 3, kEventQueueReadAndProcess);
                AidlSensorEvent r4[4]{};
                size_t n4 = fmq.readItems(r4, 4);
                uint32_t ef = fmq.efWord()->load();
                fmqOk = (n1 == 3 && n2 == 2 && n3 == 3 && n4 == 4 &&
                         r3[0].timestamp == 1000 && r3[1].timestamp == 1001 &&
                         r4[0].timestamp == 1002 && r4[1].timestamp == 2000 &&
                         r4[2].timestamp == 2001 && r4[3].timestamp == 2002 &&
                         (ef & kEventQueueReadAndProcess) != 0);
                printf("  FMQ ringbuffer wrap test: %s (n1=%zu n2=%zu n3=%zu n4=%zu ef=0x%x)\n",
                       fmqOk ? "OK" : "FAIL", n1, n2, n3, n4, ef);
            }
        }
        close(fd);
    }

    // 3. Probe MTK HAL symbol & open/get_sensors_list if permitted (note: shell uid may lack
    //    /dev/m_* permissions, so handle open() failure gracefully; never call get_sensors_list
    //    before open() because MTK initializes SensorList singleton inside open()).
    bool halOk = true;
    if (access("/vendor/lib64/hw/sensors.mediatek.V2.0.so", R_OK) == 0) {
        void* h = dlopen("/vendor/lib64/hw/sensors.mediatek.V2.0.so", RTLD_NOW);
        if (h) {
            auto* mod = reinterpret_cast<sensors_module_t*>(dlsym(h, "HMI"));
            printf("  MTK HAL dlopen OK: HMI=%p methods=%p get_sensors_list=%p\n",
                   mod, mod ? mod->common.methods : nullptr,
                   mod ? reinterpret_cast<void*>(mod->get_sensors_list) : nullptr);
            halOk = (mod != nullptr && mod->common.methods != nullptr &&
                     mod->common.methods->open != nullptr && mod->get_sensors_list != nullptr);
            if (halOk && getuid() != 2000) {
                hw_device_t* dev = nullptr;
                int err = mod->common.methods->open(&mod->common, "poll", &dev);
                if (err == 0 && dev) {
                    const sensor_t* list = nullptr;
                    int cnt = mod->get_sensors_list(mod, &list);
                    printf("  MTK HAL open+list: %d sensors found\n", cnt);
                    for (int i = 0; i < cnt; ++i) {
                        if (list[i].type == 22 || list[i].type == 33171036 ||
                            (list[i].name && strstr(list[i].name, "pickup"))) {
                            printf("    R2W candidate: handle=0x%x type=%d flags=0x%lx name='%s' strType='%s'\n",
                                   list[i].handle, list[i].type, (unsigned long)list[i].flags,
                                   list[i].name ? list[i].name : "",
                                   list[i].stringType ? list[i].stringType : "");
                        }
                    }
                    halOk = (cnt > 0);
                    if (dev->close) dev->close(dev);
                }
            }
        } else {
            printf("  MTK HAL dlopen failed (may be normal under shell namespace): %s\n", dlerror());
        }
    }

    // 4. Test Binder interface version, hash, and getSensorsList parceling
    CachedSensorInfo dummy{};
    dummy.handle = 0x16;
    dummy.name = "tilt";
    dummy.vendor = "mtk";
    dummy.version = 1;
    dummy.type = 22;
    dummy.typeAsString = "android.sensor.tilt_detector";
    dummy.flags = 7;
    gSensorsList = {dummy};
    gSensorMap[0x16] = dummy;

    AIBinder_Class* cls = AIBinder_Class_define(
            kISensorsDescriptor, onCreateSensors, onDestroySensors, onTransactSensors);
    AIBinder* b = AIBinder_new(cls, nullptr);
    AIBinder_markVintfStability(b);

    AParcel *in = nullptr, *out = nullptr;
    AStatus* st = nullptr;
    int32_t ver = -1, listCnt = -1, firstHandle = -1;
    AIBinder_prepareTransaction(b, &in);
    AIBinder_transact(b, kTxGetInterfaceVersion, &in, &out, 0);
    AParcel_readStatusHeader(out, &st);
    AParcel_readInt32(out, &ver);
    AStatus_delete(st); AParcel_delete(out);

    in = nullptr; out = nullptr; st = nullptr;
    AIBinder_prepareTransaction(b, &in);
    AIBinder_transact(b, kTxGetSensorsList, &in, &out, 0);
    AParcel_readStatusHeader(out, &st);
    AParcel_readInt32(out, &listCnt);
    int32_t nn = 0, sz = 0;
    AParcel_readInt32(out, &nn);
    AParcel_readInt32(out, &sz);
    AParcel_readInt32(out, &firstHandle);
    AStatus_delete(st); AParcel_delete(out);
    AIBinder_decStrong(b);

    printf("  Binder tx test: ver=%d listCnt=%d firstHandle=0x%x\n", ver, listCnt, firstHandle);
    return (convOk && fmqOk && halOk && ver == 3 && listCnt == 1 && firstHandle == 0x16) ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc > 1 && strcmp(argv[1], "--self-test") == 0) {
        return runSelfTest();
    }

    BRIDGE_LOG_BOOT("SensorsAidlBridge v3 starting (MTK sensors -> AIDL V3 ISensors + R2W, debug prop=%s)...",
                    cos_bridge_log::kDebugPropName);

    if (!loadMtkSensorsHal()) {
        ALOGE("Failed to load MTK sensors HAL! Exiting.");
        return 1;
    }

    ABinderProcess_setThreadPoolMaxThreadCount(4);
    ABinderProcess_startThreadPool();

    AIBinder_Class* cls = AIBinder_Class_define(
            kISensorsDescriptor, onCreateSensors, onDestroySensors, onTransactSensors);
    AIBinder* binder = AIBinder_new(cls, nullptr);
    AIBinder_markVintfStability(binder);

    binder_status_t st = AServiceManager_addService(binder, kISensorsInstance);
    if (st != STATUS_OK) {
        ALOGE("AServiceManager_addService(%s) failed: %d", kISensorsInstance, st);
        return 1;
    }
    BRIDGE_LOG_BOOT("Registered %s (%zu sensors) successfully!", kISensorsInstance, gSensorsList.size());
    ABinderProcess_joinThreadPool();
    ALOGE("ABinderProcess_joinThreadPool() exited unexpectedly!");
    return 1;
}
