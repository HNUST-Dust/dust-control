/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "pdo_schema.hpp"

namespace dust_control::ethercat {

enum class AdapterProtocol : uint8_t { kDtg1, kDta1, kDta2 };

}  // namespace dust_control::ethercat

namespace dust_control::ethercat::profiles {

struct CanTxRoute {
    uint8_t bus = 0;
    uint16_t command = 0;
    std::array<uint8_t, 8> safe_idle{};
};

struct CanRxRoute {
    uint8_t bus = 0;
    uint16_t feedback = 0;
};

inline constexpr std::array<uint8_t, 8> kZeroCurrent{0, 0, 0, 0, 0, 0, 0, 0};
inline constexpr std::array<uint8_t, 8> kDmDisable{0xff, 0xff, 0xff, 0xff,
                                                   0xff, 0xff, 0xff, 0xfd};

// Adapter 1 (DTA1):
//   CAN0 TX (2): 0x200 friction wheels (2x C620), 0x004 gimbal pitch (DM4310)
//   CAN0 RX (3): 0x201 friction_left, 0x202 friction_right, 0x014 gimbal_pitch
//   UART5 RX: DBUS (0x41 @60), UART1 RX/TX: VT03 (0x46 @120 / 0x48 @rx30 / 0x47 @180)
//   Onboard SPI3 IMU: 28 B compact page (0x45 @30)
inline constexpr uint32_t kDta1Signature = 0x44544131U;
inline constexpr uint32_t kDta1RxBytes = 90U;
inline constexpr uint32_t kDta1TxBytes = 190U;
inline constexpr size_t kDta1RxAckOffset = 20U;
inline constexpr size_t kDta1Vt03TxOffset = 30U;
inline constexpr size_t kDta1OnboardImuOffset = 30U;
inline constexpr size_t kDta1SbusOffset = 60U;
inline constexpr size_t kDta1Vt03RxOffset = 120U;
inline constexpr size_t kDta1Vt03TxStatusOffset = 180U;

inline constexpr std::array<pdo::Entry, 5> kDta1RxEntries{{
    {0x2050, 1, 80, 0},
    {0x2050, 2, 80, 10},
    {0x2050, 3, 80, 20},
    {0x2050, 4, 240, 30},
    {0x2050, 5, 240, 60},
}};
inline constexpr std::array<pdo::Entry, 9> kDta1TxEntries{{
    {0x3051, 1, 80, 0},
    {0x3051, 2, 80, 10},
    {0x3051, 3, 80, 20},
    {0x3051, 4, 240, 30},
    {0x3051, 5, 240, 60},
    {0x3051, 6, 240, 90},
    {0x3051, 7, 240, 120},
    {0x3051, 8, 240, 150},
    {0x3051, 9, 80, 180},
}};
inline constexpr std::array<uint32_t, 19> kDta1StartupValues{{
    0, 0, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1,
}};
inline constexpr std::array<CanTxRoute, 2> kDta1TxRoutes{{
    {0, 0x200, kZeroCurrent},
    {0, 0x004, kDmDisable},
}};
inline constexpr std::array<CanRxRoute, 3> kDta1RxRoutes{{
    {0, 0x201},
    {0, 0x202},
    {0, 0x014},
}};

// Adapter 2 (DTA2):
//   CAN3 (right leg): 0x200/0x201 wheel, 0x001/0x011 joint B, 0x002/0x012 joint D
//   CAN1 (left leg):  0x200/0x201 wheel, 0x000/0x010 joint B, 0x003/0x013 joint D
//   CAN2 (yaw/feed):  0x005/0x015 DM4310 yaw, 0x200/0x201 DJI 2006 feeder (C610)
//   Onboard SPI3 IMU: 28 B compact page (0x45 @80), UART2 HI91: 60 B compact (0x44 @110)
inline constexpr uint32_t kDta2Signature = 0x44544132U;
inline constexpr uint32_t kDta2RxBytes = 80U;
inline constexpr uint32_t kDta2TxBytes = 170U;
inline constexpr size_t kDta2ChassisSlots = 6U;
inline constexpr size_t kDta2OnboardImuOffset = 80U;
inline constexpr size_t kDta2Hi91Offset = 110U;

inline constexpr std::array<pdo::Entry, 8> kDta2RxEntries{{
    {0x2050, 1, 80, 0},
    {0x2050, 2, 80, 10},
    {0x2050, 3, 80, 20},
    {0x2050, 4, 80, 30},
    {0x2050, 5, 80, 40},
    {0x2050, 6, 80, 50},
    {0x2050, 7, 80, 60},
    {0x2050, 8, 80, 70},
}};
inline constexpr std::array<pdo::Entry, 11> kDta2TxEntries{{
    {0x3051, 1, 80, 0},
    {0x3051, 2, 80, 10},
    {0x3051, 3, 80, 20},
    {0x3051, 4, 80, 30},
    {0x3051, 5, 80, 40},
    {0x3051, 6, 80, 50},
    {0x3051, 7, 80, 60},
    {0x3051, 8, 80, 70},
    {0x3051, 9, 240, 80},
    {0x3051, 10, 240, 110},
    {0x3051, 11, 240, 140},
}};
inline constexpr std::array<uint32_t, 19> kDta2StartupValues{{
    0, 0, 0, 3, 2, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1,
}};
inline constexpr std::array<CanTxRoute, 8> kDta2TxRoutes{{
    {3, 0x200, kZeroCurrent},
    {3, 0x001, kDmDisable},
    {3, 0x002, kDmDisable},
    {1, 0x200, kZeroCurrent},
    {1, 0x000, kDmDisable},
    {1, 0x003, kDmDisable},
    {2, 0x005, kDmDisable},
    {2, 0x200, kZeroCurrent},
}};
inline constexpr std::array<CanRxRoute, 8> kDta2RxRoutes{{
    {3, 0x201},
    {3, 0x011},
    {3, 0x012},
    {1, 0x201},
    {1, 0x010},
    {1, 0x013},
    {2, 0x015},
    {2, 0x201},
}};

// Legacy DTG1 TX/RX route views derived from generated pdo_schema.hpp.
inline constexpr std::array<CanTxRoute, 6> kDtg1TxRoutes{{
    {pdo::kRoutes[0].bus, pdo::kRoutes[0].command, kZeroCurrent},
    {pdo::kRoutes[1].bus, pdo::kRoutes[1].command, kDmDisable},
    {pdo::kRoutes[2].bus, pdo::kRoutes[2].command, kDmDisable},
    {pdo::kRoutes[3].bus, pdo::kRoutes[3].command, kZeroCurrent},
    {pdo::kRoutes[4].bus, pdo::kRoutes[4].command, kDmDisable},
    {pdo::kRoutes[5].bus, pdo::kRoutes[5].command, kDmDisable},
}};
inline constexpr std::array<CanRxRoute, 6> kDtg1RxRoutes{{
    {pdo::kRoutes[0].bus, pdo::kRoutes[0].feedback},
    {pdo::kRoutes[1].bus, pdo::kRoutes[1].feedback},
    {pdo::kRoutes[2].bus, pdo::kRoutes[2].feedback},
    {pdo::kRoutes[3].bus, pdo::kRoutes[3].feedback},
    {pdo::kRoutes[4].bus, pdo::kRoutes[4].feedback},
    {pdo::kRoutes[5].bus, pdo::kRoutes[5].feedback},
}};

inline std::span<const CanTxRoute> TxRoutesFor(AdapterProtocol protocol) {
    switch (protocol) {
        case AdapterProtocol::kDta1:
            return kDta1TxRoutes;
        case AdapterProtocol::kDta2:
            return kDta2TxRoutes;
        case AdapterProtocol::kDtg1:
        default:
            return kDtg1TxRoutes;
    }
}

inline std::span<const CanRxRoute> RxRoutesFor(AdapterProtocol protocol) {
    switch (protocol) {
        case AdapterProtocol::kDta1:
            return kDta1RxRoutes;
        case AdapterProtocol::kDta2:
            return kDta2RxRoutes;
        case AdapterProtocol::kDtg1:
        default:
            return kDtg1RxRoutes;
    }
}

inline std::span<const CanTxRoute> ChassisTxRoutesFor(AdapterProtocol protocol) {
    switch (protocol) {
        case AdapterProtocol::kDta1:
            return kDta1TxRoutes;
        case AdapterProtocol::kDta2:
            return std::span<const CanTxRoute>(kDta2TxRoutes.data(),
                                               kDta2ChassisSlots);
        case AdapterProtocol::kDtg1:
        default:
            return kDtg1TxRoutes;
    }
}

inline uint32_t SignatureFor(AdapterProtocol protocol) {
    switch (protocol) {
        case AdapterProtocol::kDta1:
            return kDta1Signature;
        case AdapterProtocol::kDta2:
            return kDta2Signature;
        case AdapterProtocol::kDtg1:
        default:
            return pdo::kSignature;
    }
}

inline uint32_t RxBytesFor(AdapterProtocol protocol) {
    switch (protocol) {
        case AdapterProtocol::kDta1:
            return kDta1RxBytes;
        case AdapterProtocol::kDta2:
            return kDta2RxBytes;
        case AdapterProtocol::kDtg1:
        default:
            return pdo::kRxBytes;
    }
}

inline uint32_t TxBytesFor(AdapterProtocol protocol) {
    switch (protocol) {
        case AdapterProtocol::kDta1:
            return kDta1TxBytes;
        case AdapterProtocol::kDta2:
            return kDta2TxBytes;
        case AdapterProtocol::kDtg1:
        default:
            return pdo::kTxBytes;
    }
}

}  // namespace dust_control::ethercat::profiles
