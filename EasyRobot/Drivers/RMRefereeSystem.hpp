#pragma once

#undef LOG_TAG
#define LOG_TAG "Referee"

#include "../Core/BaseModule.hpp"
#include "../Core/FastTopic.hpp"
#include "../Core/Types.hpp"
#include "../Core/EasyLog.hpp"
#include <cstdint>
#include <cstring>

namespace ER {
namespace Drivers {

struct RefereeFeedback {
    uint16_t shooter_17mm_heat;
    uint16_t shooter_42mm_heat;
    uint16_t buffer_energy;
    uint16_t chassis_power_limit;
    uint16_t current_HP;
    uint16_t max_HP;
    uint8_t robot_id;
    uint8_t robot_level;
    uint32_t timestamp;
};

static const uint16_t wCRC16Table[] = {
    0x0000, 0x1189, 0x2312, 0x329B, 0x4624, 0x57AD, 0x6536, 0x74BF,
    0x8C48, 0x9DC1, 0xAF5A, 0xBED3, 0xCA6C, 0xDBE5, 0xE97E, 0xF8F7,
    0x1081, 0x0108, 0x3393, 0x221A, 0x56A5, 0x472C, 0x75B7, 0x643E,
    0x9CC9, 0x8D40, 0xBFDB, 0xAE52, 0xDAED, 0xCB64, 0xF9FF, 0xE876,
    0x2102, 0x308B, 0x0210, 0x1399, 0x6726, 0x76AF, 0x4434, 0x55BD,
    0xAD4A, 0xBCC3, 0x8E58, 0x9FD1, 0xEB6E, 0xFAE7, 0xC87C, 0xD9F5,
    0x3183, 0x200A, 0x1291, 0x0318, 0x77A7, 0x662E, 0x54B5, 0x453C,
    0xBDCB, 0xAC42, 0x9ED9, 0x8F50, 0xFBEF, 0xEA66, 0xD8FD, 0xC974,
    0x4204, 0x538D, 0x6116, 0x709F, 0x0420, 0x15A9, 0x2732, 0x36BB,
    0xCE4C, 0xDFC5, 0xED5E, 0xFCD7, 0x8868, 0x99E1, 0xAB7A, 0xBAF3,
    0x5285, 0x430C, 0x7197, 0x601E, 0x14A1, 0x0528, 0x37B3, 0x263A,
    0xDECD, 0xCF44, 0xFDDF, 0xEC56, 0x98E9, 0x8960, 0xBBFB, 0xAA72,
    0x6306, 0x728F, 0x4014, 0x519D, 0x2522, 0x34AB, 0x0630, 0x17B9,
    0xEF4E, 0xFEC7, 0xCC5C, 0xDDD5, 0xA96A, 0xB8E3, 0x8A78, 0x9BF1,
    0x7387, 0x620E, 0x5095, 0x411C, 0x35A3, 0x242A, 0x16B1, 0x0738,
    0xFFCF, 0xEE46, 0xDCDD, 0xCD54, 0xB9EB, 0xA862, 0x9AF9, 0x8B70,
    0x8408, 0x9581, 0xA71A, 0xB693, 0xC22C, 0xD3A5, 0xE13E, 0xF0B7,
    0x0840, 0x19C9, 0x2B52, 0x3ADB, 0x4E64, 0x5FED, 0x6D76, 0x7CFF,
    0x9489, 0x8500, 0xB79B, 0xA612, 0xD2AD, 0xC324, 0xF1BF, 0xE036,
    0x18C1, 0x0948, 0x3BD3, 0x2A5A, 0x5EE5, 0x4F6C, 0x7DF7, 0x6C7E,
    0xA50A, 0xB483, 0x8618, 0x9791, 0xE32E, 0xF2A7, 0xC03C, 0xD1B5,
    0x2942, 0x38CB, 0x0A50, 0x1BD9, 0x6F66, 0x7EEF, 0x4C74, 0x5DFD,
    0xB58B, 0xA402, 0x9699, 0x8710, 0xF3AF, 0xE226, 0xD0BD, 0xC134,
    0x39C3, 0x284A, 0x1AD1, 0x0B58, 0x7FE7, 0x6E6E, 0x5CF5, 0x4D7C,
    0xC60C, 0xD785, 0xE51E, 0xF497, 0x8028, 0x91A1, 0xA33A, 0xB2B3,
    0x4A44, 0x5BCD, 0x6956, 0x78DF, 0x0C60, 0x1DE9, 0x2F72, 0x3EFB,
    0xD68D, 0xC704, 0xF59F, 0xE416, 0x90A9, 0x8120, 0xB3BB, 0xA232,
    0x5AC5, 0x4B4C, 0x79D7, 0x685E, 0x1CE1, 0x0D68, 0x3FF3, 0x2E7A,
    0xE70E, 0xF687, 0xC41C, 0xD595, 0xA12A, 0xB0A3, 0x8238, 0x93B1,
    0x6B46, 0x7ACF, 0x4854, 0x59DD, 0x2D62, 0x3CEB, 0x0E70, 0x1FF9,
    0xF78F, 0xE606, 0xD49D, 0xC514, 0xB1AB, 0xA022, 0x92B9, 0x8330,
    0x7BC7, 0x6A4E, 0x58D5, 0x495C, 0x3DE3, 0x2C6A, 0x1EF1, 0x0F78
};

static const uint8_t aucCRCHi[] = {
    0x00, 0x5E, 0xBC, 0xE2, 0x61, 0x3F, 0xDD, 0x83, 0xC2, 0x9C, 0x7E, 0x20, 0xA3, 0xFD, 0x1F, 0x41,
    0x9D, 0xC3, 0x21, 0x7F, 0xFC, 0xA2, 0x40, 0x1E, 0x5F, 0x01, 0xE3, 0xBD, 0x3E, 0x60, 0x82, 0xDC,
    0x23, 0x7D, 0x9F, 0xC1, 0x42, 0x1C, 0xFE, 0xA0, 0xE1, 0xBF, 0x5D, 0x03, 0x80, 0xDE, 0x3C, 0x62,
    0xBE, 0xE0, 0x02, 0x5C, 0xDF, 0x81, 0x63, 0x3D, 0x7C, 0x22, 0xC0, 0x9E, 0x1D, 0x43, 0xA1, 0xFF,
    0x46, 0x18, 0xFA, 0xA4, 0x27, 0x79, 0x9B, 0xC5, 0x84, 0xDA, 0x38, 0x66, 0xE5, 0xBB, 0x59, 0x07,
    0xDB, 0x85, 0x67, 0x39, 0xBA, 0xE4, 0x06, 0x58, 0x19, 0x47, 0xA5, 0xFB, 0x78, 0x26, 0xC4, 0x9A,
    0x65, 0x3B, 0xD9, 0x87, 0x04, 0x5A, 0xB8, 0xE6, 0xA7, 0xF9, 0x1B, 0x45, 0xC6, 0x98, 0x7A, 0x24,
    0xF8, 0xA6, 0x44, 0x1A, 0x99, 0xC7, 0x25, 0x7B, 0x3A, 0x64, 0x86, 0xD8, 0x5B, 0x05, 0xE7, 0xB9,
    0x8C, 0xD2, 0x30, 0x6E, 0xED, 0xB3, 0x51, 0x0F, 0x4E, 0x10, 0xF2, 0xAC, 0x2F, 0x71, 0x93, 0xCD,
    0x11, 0x4F, 0xAD, 0xF3, 0x70, 0x2E, 0xCC, 0x92, 0xD3, 0x8D, 0x6F, 0x31, 0xB2, 0xEC, 0x0E, 0x50,
    0xAF, 0xF1, 0x13, 0x4D, 0xCE, 0x90, 0x72, 0x2C, 0x6D, 0x33, 0xD1, 0x8F, 0x0C, 0x52, 0xB0, 0xEE,
    0x32, 0x6C, 0x8E, 0xD0, 0x53, 0x0D, 0xEF, 0xB1, 0xF0, 0xAE, 0x4C, 0x12, 0x91, 0xCF, 0x2D, 0x73,
    0xCA, 0x94, 0x76, 0x28, 0xAB, 0xF5, 0x17, 0x49, 0x08, 0x56, 0xB4, 0xEA, 0x69, 0x37, 0xD5, 0x8B,
    0x57, 0x09, 0xEB, 0xB5, 0x36, 0x68, 0x8A, 0xD4, 0x95, 0xCB, 0x29, 0x77, 0xF4, 0xAA, 0x48, 0x16,
    0xE9, 0xB7, 0x55, 0x0B, 0x88, 0xD6, 0x34, 0x6A, 0x2B, 0x75, 0x97, 0xC9, 0x4A, 0x14, 0xF6, 0xA8,
    0x74, 0x2A, 0xC8, 0x96, 0x15, 0x4B, 0xA9, 0xF7, 0xB6, 0xE8, 0x0A, 0x54, 0xD7, 0x89, 0x6B, 0x35
};

inline uint8_t getCRC8CheckSum(uint8_t* pchMessage, uint32_t dwLength, uint8_t ucCRC8) {
    uint8_t ucIndex;
    while (dwLength--) {
        ucIndex = ucCRC8 ^ (*pchMessage++);
        ucCRC8 = aucCRCHi[ucIndex];
    }
    return ucCRC8;
}

inline uint8_t verifyCRC8CheckSum(uint8_t* pchMessage, uint32_t dwLength) {
    if (pchMessage == nullptr || dwLength <= 2) return 0;
    return (pchMessage[dwLength - 1] == getCRC8CheckSum(pchMessage, dwLength - 1, 0xFF));
}

inline uint16_t getCRC16CheckSum(uint8_t* pchMessage, uint32_t dwLength, uint16_t wCRC) {
    uint8_t chData;
    if (pchMessage == nullptr) return 0xFFFF;
    while (dwLength--) {
        chData = *pchMessage++;
        wCRC = ((wCRC) >> 8) ^ wCRC16Table[(chData) ^ ((wCRC) & 0x00FF)];
    }
    return wCRC;
}

inline uint8_t verifyCRC16CheckSum(uint8_t* pchMessage, uint32_t dwLength) {
    uint16_t wExpected;
    if (pchMessage == nullptr || dwLength <= 2) return 0;
    wExpected = getCRC16CheckSum(pchMessage, dwLength - 2, 0xFFFF);
    return ((wExpected & 0xff) == pchMessage[dwLength - 2] &&
            ((wExpected >> 8) & 0xff) == pchMessage[dwLength - 1]);
}

#pragma pack(push, 1)

struct FrameHeader {
    uint8_t SOF;
    uint16_t data_length;
    uint8_t seq;
    uint8_t CRC8;
};

enum RMCommandID : uint16_t {
    RM_CMD_GAME_STATUS = 0x0001,
    RM_CMD_GAME_RESULT = 0x0002,
    RM_CMD_GAME_ROBOT_HP = 0x0003,
    RM_CMD_EVENT_DATA = 0x0101,
    RM_CMD_REFEREE_WARNING = 0x0104,
    RM_CMD_DART_INFO = 0x0105,
    RM_CMD_ROBOT_STATUS = 0x0201,
    RM_CMD_POWER_HEAT_DATA = 0x0202,
    RM_CMD_ROBOT_POSITION = 0x0203,
    RM_CMD_ROBOT_BUFF = 0x0204,
    RM_CMD_ROBOT_HURT = 0x0206,
    RM_CMD_SHOOT_DATA = 0x0207,
    RM_CMD_PROJECTILE_ALLOWANCE = 0x0208,
    RM_CMD_RFID_STATUS = 0x0209,
    RM_CMD_ROBOT_INTERACTION = 0x0301,
};

struct GameStatus { uint8_t game_type : 4; uint8_t game_progress : 4; uint16_t stage_remain_time; uint64_t sync_time_stamp; };
struct GameResult { uint8_t winner; };
struct GameRobotHP { uint16_t ally_1_robot_HP; uint16_t ally_2_robot_HP; uint16_t ally_3_robot_HP; uint16_t ally_4_robot_HP; uint16_t reserved; uint16_t ally_7_robot_HP; uint16_t ally_outpost_HP; uint16_t ally_base_HP; };
struct RobotStatus { uint8_t robot_id; uint8_t robot_level; uint16_t current_HP; uint16_t maximum_HP; uint16_t shooter_barrel_cooling_value; uint16_t shooter_barrel_heat_limit; uint16_t chassis_power_limit; uint8_t power_management_gimbal_output : 1; uint8_t power_management_chassis_output : 1; uint8_t power_management_shooter_output : 1; };
struct PowerHeatData { uint16_t reserved1; uint16_t reserved2; float reserved3; uint16_t buffer_energy; uint16_t shooter_17mm_barrel_heat; uint16_t shooter_42mm_barrel_heat; };
struct RobotPosition { float x; float y; float angle; };
struct ShootData { uint8_t bullet_type; uint8_t shooter_number; uint8_t launching_frequency; float initial_speed; };
struct ProjectileAllowance { uint16_t projectile_allowance_17mm; uint16_t projectile_allowance_42mm; uint16_t remaining_gold_coin; uint16_t projectile_allowance_fortress; };
struct HurtData { uint8_t armor_id : 4; uint8_t HP_deduction_reason : 4; };
struct RefereeWarning { uint8_t level; uint8_t offending_robot_id; uint8_t count; };

#pragma pack(pop)

class RMRefereeSystem : public BaseModule {
public:
    RMRefereeSystem()
        : BaseModule("RMRefereeSystem", Frequency::Freq_50Hz)
        , fb_topic_(nullptr)
    {
        std::memset(&data_, 0, sizeof(data_));
    }

    RMRefereeSystem(const char* name, Frequency freq, TopicId topic_fb)
        : BaseModule(name, freq)
        , fb_topic_(&get_topic<RefereeFeedback>(topic_fb))
    {
        std::memset(&data_, 0, sizeof(data_));
    }

    RMRefereeSystem(RMRefereeSystem&& other) noexcept
        : BaseModule(std::move(other))
        , fb_topic_(other.fb_topic_)
    {
        std::memcpy(&data_, &other.data_, sizeof(data_));
        other.fb_topic_ = nullptr;
    }

    RMRefereeSystem& operator=(RMRefereeSystem&& other) noexcept {
        if (this != &other) {
            BaseModule::operator=(std::move(other));
            fb_topic_ = other.fb_topic_;
            std::memcpy(&data_, &other.data_, sizeof(data_));
            other.fb_topic_ = nullptr;
        }
        return *this;
    }

    bool on_init() override {
        LOG_I("Referee System initialized");
        return true;
    }
    
    void on_error(uint32_t code) override {
        LOG_E("Error 0x%08X", code);
    }

    bool parse(const uint8_t* raw_data, uint32_t len) {
        if (len < 9) return false;

        FrameHeader* header = (FrameHeader*)raw_data;
        if (header->SOF != 0xA5) return false;

        if (!verifyCRC8CheckSum((uint8_t*)raw_data, 5)) return false;

        uint16_t cmd_id = raw_data[5] | (raw_data[6] << 8);
        uint16_t data_len = header->data_length;

        if (len < static_cast<uint32_t>(7 + data_len + 2)) return false;

        if (!verifyCRC16CheckSum((uint8_t*)raw_data, 7 + data_len + 2)) return false;

        const uint8_t* data = raw_data + 7;

        switch (cmd_id) {
            case RM_CMD_GAME_STATUS:
                std::memcpy(&data_.game_status, data, sizeof(GameStatus));
                break;
            case RM_CMD_GAME_RESULT:
                std::memcpy(&data_.game_result, data, sizeof(GameResult));
                break;
            case RM_CMD_GAME_ROBOT_HP:
                std::memcpy(&data_.game_robot_hp, data, sizeof(GameRobotHP));
                break;
            case RM_CMD_ROBOT_STATUS:
                std::memcpy(&data_.robot_status, data, sizeof(RobotStatus));
                data_.robot_id = data_.robot_status.robot_id;
                data_.robot_level = data_.robot_status.robot_level;
                data_.current_HP = data_.robot_status.current_HP;
                data_.max_HP = data_.robot_status.maximum_HP;
                data_.chassis_power_limit = data_.robot_status.chassis_power_limit;
                break;
            case RM_CMD_POWER_HEAT_DATA:
                std::memcpy(&data_.power_heat_data, data, sizeof(PowerHeatData));
                data_.buffer_energy = data_.power_heat_data.buffer_energy;
                data_.shooter_17mm_heat = data_.power_heat_data.shooter_17mm_barrel_heat;
                data_.shooter_42mm_heat = data_.power_heat_data.shooter_42mm_barrel_heat;
                break;
            case RM_CMD_ROBOT_POSITION:
                std::memcpy(&data_.robot_position, data, sizeof(RobotPosition));
                break;
            case RM_CMD_SHOOT_DATA:
                std::memcpy(&data_.shoot_data, data, sizeof(ShootData));
                break;
            case RM_CMD_PROJECTILE_ALLOWANCE:
                std::memcpy(&data_.projectile_allowance, data, sizeof(ProjectileAllowance));
                break;
            case RM_CMD_ROBOT_HURT:
                std::memcpy(&data_.hurt_data, data, sizeof(HurtData));
                break;
            case RM_CMD_REFEREE_WARNING:
                std::memcpy(&data_.referee_warning, data, sizeof(RefereeWarning));
                break;
            default:
                break;
        }

        publish_feedback();
        return true;
    }

    constexpr uint32_t get_frequency() const { return 50; }

    uint16_t getBufferEnergy() const { return data_.buffer_energy; }
    uint16_t getShooter17mmHeat() const { return data_.shooter_17mm_heat; }
    uint16_t getShooter42mmHeat() const { return data_.shooter_42mm_heat; }
    uint16_t getChassisPowerLimit() const { return data_.chassis_power_limit; }
    uint16_t getCurrentHP() const { return data_.current_HP; }
    uint8_t getRobotID() const { return data_.robot_id; }
    uint8_t getRobotLevel() const { return data_.robot_level; }

private:
    void publish_feedback() {
        if (!fb_topic_) return;
        RefereeFeedback fb;
        fb.shooter_17mm_heat = data_.shooter_17mm_heat;
        fb.shooter_42mm_heat = data_.shooter_42mm_heat;
        fb.buffer_energy = data_.buffer_energy;
        fb.chassis_power_limit = data_.chassis_power_limit;
        fb.current_HP = data_.current_HP;
        fb.max_HP = data_.max_HP;
        fb.robot_id = data_.robot_id;
        fb.robot_level = data_.robot_level;
        fb.timestamp = HAL_GetTick();
        fb_topic_->publish(fb);
    }

    struct RefereeData {
        GameStatus game_status;
        GameResult game_result;
        GameRobotHP game_robot_hp;
        RobotStatus robot_status;
        PowerHeatData power_heat_data;
        RobotPosition robot_position;
        ShootData shoot_data;
        ProjectileAllowance projectile_allowance;
        HurtData hurt_data;
        RefereeWarning referee_warning;

        uint16_t shooter_17mm_heat;
        uint16_t shooter_42mm_heat;
        uint16_t buffer_energy;
        uint16_t chassis_power_limit;
        uint16_t current_HP;
        uint16_t max_HP;
        uint8_t robot_id;
        uint8_t robot_level;
    };

    RefereeData data_;
    FastTopic<RefereeFeedback>* fb_topic_;
};

}
}
