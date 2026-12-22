#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "display/oled_display.h"
#include "system_reset.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "mcp_server.h"
#include "lamp_controller.h"
#include "led/single_led.h"

#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <driver/ledc.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_log.h>
#include <string>
#include <wifi_station.h>

#define TAG "ESP32-Music-Bread-Board"

namespace {

// Timer 1: 50 Hz servo PWM on SERVO_GPIO (GPIO 13)
constexpr ledc_mode_t kPwmMode = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t kServoTimer = LEDC_TIMER_1;
constexpr ledc_channel_t kServoChannel = LEDC_CHANNEL_1;
constexpr ledc_timer_bit_t kServoDutyRes = LEDC_TIMER_14_BIT;

// Timer 2: 2 kHz L293D EN1/EN2 speed PWM on MOTOR_PWM_GPIO (GPIO 16)
constexpr ledc_timer_t kMotorTimer = LEDC_TIMER_2;
constexpr ledc_channel_t kMotorChannel = LEDC_CHANNEL_2;
constexpr ledc_timer_bit_t kMotorDutyRes = LEDC_TIMER_10_BIT;
constexpr uint32_t kMotorFreqHz = 2000;

uint32_t AngleToDuty(int angle) {
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;
    uint32_t pulse_us = SERVO_MIN_PULSE_US +
        ((SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US) * static_cast<uint32_t>(angle)) / 180U;
    uint32_t max_duty = (1U << kServoDutyRes) - 1U;
    return (pulse_us * max_duty) / 20000U;
}

void SetServoAngle(int angle) {
    ESP_ERROR_CHECK(ledc_set_duty(kPwmMode, kServoChannel, AngleToDuty(angle)));
    ESP_ERROR_CHECK(ledc_update_duty(kPwmMode, kServoChannel));
}

void SetMotorSpeed(int speed_percent) {
    if (speed_percent < 0) speed_percent = 0;
    if (speed_percent > 100) speed_percent = 100;
    uint32_t max_duty = (1U << kMotorDutyRes) - 1U;
    uint32_t duty = (max_duty * static_cast<uint32_t>(speed_percent)) / 100U;
    ESP_ERROR_CHECK(ledc_set_duty(kPwmMode, kMotorChannel, duty));
    ESP_ERROR_CHECK(ledc_update_duty(kPwmMode, kMotorChannel));
}

void SetMotorPins(int in1, int in2, int in3, int in4) {
    gpio_set_level(MOTOR_IN1_GPIO, in1);
    gpio_set_level(MOTOR_IN2_GPIO, in2);
    gpio_set_level(MOTOR_IN3_GPIO, in3);
    gpio_set_level(MOTOR_IN4_GPIO, in4);
}

void ApplyRobotMove(const std::string& action, int speed_percent) {
    if (action == "forward") {
        SetMotorSpeed(speed_percent);
        SetMotorPins(1, 0, 1, 0);
    } else if (action == "backward") {
        SetMotorSpeed(speed_percent);
        SetMotorPins(0, 1, 0, 1);
    } else if (action == "left") {
        SetMotorSpeed(speed_percent);
        SetMotorPins(0, 1, 1, 0);
    } else if (action == "right") {
        SetMotorSpeed(speed_percent);
        SetMotorPins(1, 0, 0, 1);
    } else {
        SetMotorPins(0, 0, 0, 0);
        SetMotorSpeed(0);
    }
}

void InitActuators() {
    ledc_timer_config_t servo_timer = {
        .speed_mode = kPwmMode,
        .duty_resolution = kServoDutyRes,
        .timer_num = kServoTimer,
        .freq_hz = 50,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&servo_timer));

    ledc_channel_config_t servo_ch = {
        .gpio_num = SERVO_GPIO,
        .speed_mode = kPwmMode,
        .channel = kServoChannel,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = kServoTimer,
        .duty = AngleToDuty(90),
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&servo_ch));

    gpio_config_t dir_cfg = {
        .pin_bit_mask = (1ULL << MOTOR_IN1_GPIO) |
                        (1ULL << MOTOR_IN2_GPIO) |
                        (1ULL << MOTOR_IN3_GPIO) |
                        (1ULL << MOTOR_IN4_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&dir_cfg));
    SetMotorPins(0, 0, 0, 0);

    ledc_timer_config_t motor_timer = {
        .speed_mode = kPwmMode,
        .duty_resolution = kMotorDutyRes,
        .timer_num = kMotorTimer,
        .freq_hz = kMotorFreqHz,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&motor_timer));

    ledc_channel_config_t motor_ch = {
        .gpio_num = MOTOR_PWM_GPIO,
        .speed_mode = kPwmMode,
        .channel = kMotorChannel,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = kMotorTimer,
        .duty = 0,
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&motor_ch));
}

void InitializeActuatorTools() {
    InitActuators();

    auto& mcp_server = McpServer::GetInstance();

    mcp_server.AddTool(
        "self.servo.set_angle",
        "Rotate the servo motor to an angle between 0 and 180 degrees (90 is center).",
        PropertyList({
            Property("angle", kPropertyTypeInteger, 0, 180),
        }),
        [](const PropertyList& properties) -> ReturnValue {
            SetServoAngle(properties["angle"].value<int>());
            return true;
        });

    mcp_server.AddTool(
        "self.robot.move",
        "Drive the robot wheels. Valid action values: forward, backward, left, right, stop. Speed is 0 to 100 percent.",
        PropertyList({
            Property("action", kPropertyTypeString),
            Property("speed", kPropertyTypeInteger, 75, 0, 100),
        }),
        [](const PropertyList& properties) -> ReturnValue {
            std::string action = properties["action"].value<std::string>();
            int speed = properties["speed"].value<int>();
            ApplyRobotMove(action, speed);
            return true;
        });
}

}  // namespace

class CompactWifiBoard : public WifiBoard {
private:
    i2c_master_bus_handle_t display_i2c_bus_ = nullptr;
    esp_lcd_panel_io_handle_t panel_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    Display* display_ = nullptr;
    Button boot_button_;
    Button touch_button_;
    Button asr_button_;

    void InitializeDisplayI2c() {
        i2c_master_bus_config_t bus_config = {
            .i2c_port = (i2c_port_t)0,
            .sda_io_num = DISPLAY_SDA_PIN,
            .scl_io_num = DISPLAY_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = {
                .enable_internal_pullup = 1,
            },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &display_i2c_bus_));
    }

    void InitializeSsd1306Display() {
        esp_lcd_panel_io_i2c_config_t io_config = {
            .dev_addr = 0x3C,
            .on_color_trans_done = nullptr,
            .user_ctx = nullptr,
            .control_phase_bytes = 1,
            .dc_bit_offset = 6,
            .lcd_cmd_bits = 8,
            .lcd_param_bits = 8,
            .flags = {
                .dc_low_on_data = 0,
                .disable_control_phase = 0,
            },
            .scl_speed_hz = 400 * 1000,
        };
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c_v2(display_i2c_bus_, &io_config, &panel_io_));

        ESP_LOGI(TAG, "Install SSD1306 driver");
        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = -1;
        panel_config.bits_per_pixel = 1;

        esp_lcd_panel_ssd1306_config_t ssd1306_config = {
            .height = static_cast<uint8_t>(DISPLAY_HEIGHT),
        };
        panel_config.vendor_config = &ssd1306_config;

#ifdef CONFIG_OLED_SH1106_128X64
        ESP_ERROR_CHECK(esp_lcd_new_panel_sh1106(panel_io_, &panel_config, &panel_));
#else
        ESP_ERROR_CHECK(esp_lcd_new_panel_ssd1306(panel_io_, &panel_config, &panel_));
#endif
        ESP_LOGI(TAG, "SSD1306 driver installed");

        ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_));
        if (esp_lcd_panel_init(panel_) != ESP_OK) {
            ESP_LOGE(TAG, "Failed to initialize display");
            display_ = new NoDisplay();
            return;
        }
        ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_, false));

        ESP_LOGI(TAG, "Turning display on");
        ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_, true));

        display_ = new OledDisplay(panel_io_, panel_, DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting && !WifiStation::GetInstance().IsConnected()) {
                ResetWifiConfiguration();
            }
            app.ToggleChatState();
        });

        touch_button_.OnPressDown([this]() {
            Application::GetInstance().StartListening();
        });
        touch_button_.OnPressUp([this]() {
            Application::GetInstance().StopListening();
        });

        asr_button_.OnClick([this]() {
            std::string wake_word = "你好小智";
            Application::GetInstance().WakeWordInvoke(wake_word);
        });
    }

    void InitializeTools() {
        static LampController lamp(LAMP_GPIO);
        InitializeActuatorTools();
    }

public:
    CompactWifiBoard() :
        boot_button_(BOOT_BUTTON_GPIO),
        touch_button_(TOUCH_BUTTON_GPIO),
        asr_button_(ASR_BUTTON_GPIO) {
        InitializeDisplayI2c();
        InitializeSsd1306Display();
        InitializeButtons();
        InitializeTools();
    }

    virtual Led* GetLed() override {
        static SingleLed led(BUILTIN_LED_GPIO);
        return &led;
    }

    virtual AudioCodec* GetAudioCodec() override {
#ifdef AUDIO_I2S_METHOD_SIMPLEX
        static NoAudioCodecSimplex audio_codec(
            AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_SPK_GPIO_BCLK, AUDIO_I2S_SPK_GPIO_LRCK, AUDIO_I2S_SPK_GPIO_DOUT,
            AUDIO_I2S_MIC_GPIO_SCK, AUDIO_I2S_MIC_GPIO_WS, AUDIO_I2S_MIC_GPIO_DIN);
#else
        static NoAudioCodecDuplex audio_codec(
            AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS, AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN);
#endif
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }
};

DECLARE_BOARD(CompactWifiBoard);
