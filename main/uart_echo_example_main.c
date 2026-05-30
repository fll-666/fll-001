/* UART Echo Example

   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/
#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include <stdlib.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_system.h"
#include "esp_log.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "sdkconfig.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

/**
 * This is an example which echos any data it receives on configured UART back to the sender,
 * with hardware flow control turned off. It does not use UART driver event queue.
 *
 * - Port: configured UART
 * - Receive (Rx) buffer: on
 * - Transmit (Tx) buffer: off
 * - Flow control: off
 * - Event queue: off
 * - Pin assignment: see defines below (See Kconfig)
 */

#define ECHO_TEST_TXD (CONFIG_EXAMPLE_UART_TXD)
#define ECHO_TEST_RXD (CONFIG_EXAMPLE_UART_RXD)
#define ECHO_TEST_RTS (UART_PIN_NO_CHANGE)
#define ECHO_TEST_CTS (UART_PIN_NO_CHANGE)

#define ECHO_UART_PORT_NUM      (CONFIG_EXAMPLE_UART_PORT_NUM)
#define ECHO_UART_BAUD_RATE     (CONFIG_EXAMPLE_UART_BAUD_RATE)
#define ECHO_TASK_STACK_SIZE    (CONFIG_EXAMPLE_TASK_STACK_SIZE)

static const char *TAG = "UART TEST";

static const char* led_test_pass = "LED IS ON";
static const char* led_test_faild = "LED IS OFF";

#define BUF_SIZE (128)

#define OUT1  GPIO_NUM_6
#define OUT2  GPIO_NUM_19
#define OUT3  GPIO_NUM_3
#define OUT4  GPIO_NUM_7
#define GPIO_INPUT_IO_10  GPIO_NUM_10


#define J1_CTRL   GPIO_NUM_0
#define J2_CTRL   GPIO_NUM_2
#define J3_CTRL   GPIO_NUM_18
#define J4_CTRL   GPIO_NUM_8

#define VOL_TEST_DELAY  3000

#define GPIO_OUTPUT_PIN_SEL  ((1ULL<<OUT1) |/*(1ULL<<OUT5)|*/ (1ULL<<OUT2)| (1ULL<<OUT3)|(1ULL<<OUT4) |(1ULL<<J1_CTRL)|(1ULL<<J2_CTRL)|(1ULL<<J3_CTRL)|(1ULL<<J4_CTRL)) 

// Interrupt detcek
#define GPIO_OUTPUT_PIN_9  (1ULL<<GPIO_NUM_9)
#define GPIO_OUTPUT_IO_9    GPIO_NUM_9
int io_level = 0;
// #define ESP_INTR_FLAG_DEFAULT 0
// static QueueHandle_t gpio_evt_queue = NULL;
// #define QUEUE_DEEPTH 1

// static void IRAM_ATTR gpio_isr_handler(void* arg)
// {
//     uint32_t gpio_num = (uint32_t) arg;
//     xQueueSendFromISR(gpio_evt_queue, &gpio_num, NULL);
// }

// static void gpio_inter_task_example(void* arg)
// {
//     for(;;) {
//         io_level = gpio_get_level(GPIO_NUM_9);
//         ESP_LOGI(TAG, "Current level is %d", io_level);
//         if(io_level == 0)
//         {
//             printf("\nLED TEST PASS\n");
//         }else
//         {
//              printf("\nLED IS OFF\n");
//         }
//         vTaskDelay(pdMS_TO_TICKS(1000));
//     }
// }


// static void interrupt_io_init()
// {
//     gpio_config_t io_conf = {};

//     //interrupt of rising edge
//     io_conf.intr_type = GPIO_INTR_DISABLE;
//     //bit mask of the pins, use GPIO4/5 here
//     io_conf.pin_bit_mask = GPIO_INPUT_PIN_SEL;
//     //set as input mode
//     io_conf.mode = GPIO_MODE_INPUT;
//     //enable pull-up mode
//     io_conf.pull_down_en = 1;
//     gpio_config(&io_conf);

//     //gpio_set_intr_type(GPIO_INPUT_IO_0, GPIO_INTR_ANYEDGE);
//     //create a queue to handle gpio event from isr
//     // gpio_evt_queue = xQueueCreate(QUEUE_DEEPTH, sizeof(uint32_t));
//     // //install gpio isr service
//     // gpio_install_isr_service(ESP_INTR_FLAG_DEFAULT);
//     // //hook isr handler for specific gpio pin
//     // gpio_isr_handler_add(INTRUPTPIN, gpio_isr_handler, (void*) GPIO_NUM_9);

//     xTaskCreate(gpio_inter_task_example, "interrupt_task_example", 2048, NULL, 10, NULL);
// }

//*********************************commen test************************************/
struct Command {
    const char *command;
    int gpio_pin;
    int gpio_level;
};

struct Command commands[] = {
        {"CTRL1_ON",  OUT1, 0},
        {"CTRL1_OFF", OUT1, 1},
        {"CTRL2_ON", OUT2, 0},
        {"CTRL2_OFF", OUT2, 1},
        {"CTRL3_ON", OUT3, 0},
        {"CTRL3_OFF",OUT3, 1},
        {"CTRL4_ON", OUT4, 0},
        {"CTRL4_OFF", OUT4, 1},
        {"CTRL5_ON",  J1_CTRL, 1},
        {"CTRL5_OFF", J1_CTRL, 0},
        {"CTRL6_ON", J2_CTRL, 1},
        {"CTRL6_OFF", J2_CTRL, 0},
        {"CTRL7_ON", J3_CTRL, 1},
        {"CTRL7_OFF",J3_CTRL, 0},
        {"CTRL8_ON", J4_CTRL, 1},
        {"CTRL8_OFF", J4_CTRL, 0},
        // {"CTRL9_ON", OUT5, 0},
        // {"CTRL9_OFF",OUT5, 1},
        {"CTRL10_ON",0, 1},
        {"READ_LEVEL",0, 1},
    };


// ADC config
#define EXAMPLE_ADC1_CHAN0          ADC_CHANNEL_1
#define EXAMPLE_ADC_ATTEN           ADC_ATTEN_DB_11
bool do_calibration1_chan0;
adc_cali_handle_t adc1_cali_chan0_handle = NULL;
adc_oneshot_unit_handle_t adc1_handle;
static int adc_raw[1][10];
static int voltage[1][10];
static bool example_adc_calibration_init(adc_unit_t unit, adc_channel_t channel, adc_atten_t atten, adc_cali_handle_t *out_handle);
static void example_adc_calibration_deinit(adc_cali_handle_t handle);
uint16_t adc_result = 0 ;
/*---------------------------------------------------------------
        ADC Calibration
---------------------------------------------------------------*/
static bool example_adc_calibration_init(adc_unit_t unit, adc_channel_t channel, adc_atten_t atten, adc_cali_handle_t *out_handle)
{
    adc_cali_handle_t handle = NULL;
    esp_err_t ret = ESP_FAIL;
    bool calibrated = false;

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    if (!calibrated) {
        ESP_LOGI(TAG, "calibration scheme version is %s", "Curve Fitting");
        adc_cali_curve_fitting_config_t cali_config = {
            .unit_id = unit,
            .chan = channel,
            .atten = atten,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        ret = adc_cali_create_scheme_curve_fitting(&cali_config, &handle);
        if (ret == ESP_OK) {
            calibrated = true;
        }
    }
#endif

    *out_handle = handle;
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "Calibration Success");
    } else if (ret == ESP_ERR_NOT_SUPPORTED || !calibrated) {
        ESP_LOGW(TAG, "eFuse not burnt, skip software calibration");
    } else {
        ESP_LOGE(TAG, "Invalid arg or no memory");
    }

    return calibrated;
}

static void example_adc_calibration_deinit(adc_cali_handle_t handle)
{
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    ESP_LOGI(TAG, "deregister %s calibration scheme", "Curve Fitting");
    ESP_ERROR_CHECK(adc_cali_delete_scheme_curve_fitting(handle));

#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    ESP_LOGI(TAG, "deregister %s calibration scheme", "Line Fitting");
    ESP_ERROR_CHECK(adc_cali_delete_scheme_line_fitting(handle));
#endif
}



// void adc_init()
// {
//     //-------------ADC1 Init---------------//
//     adc_oneshot_unit_init_cfg_t init_config1 = {
//         .unit_id = ADC_UNIT_1,
//     };
//     ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config1, &adc1_handle));

//     //-------------ADC1 Config---------------//
//     adc_oneshot_chan_cfg_t config = {
//         .bitwidth = ADC_BITWIDTH_DEFAULT,
//         .atten = EXAMPLE_ADC_ATTEN,
//     };
//     ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, EXAMPLE_ADC1_CHAN0, &config));    
//     do_calibration1_chan0 = example_adc_calibration_init(ADC_UNIT_1, EXAMPLE_ADC1_CHAN0, EXAMPLE_ADC_ATTEN, &adc1_cali_chan0_handle);
// }

// static void adc_task(void *arg)
// {
//     ESP_LOGE(TAG, "adc task satrt");
//   while (1) {
//         ESP_ERROR_CHECK(adc_oneshot_read(adc1_handle, EXAMPLE_ADC1_CHAN0, &adc_raw[0][0]));
//         ESP_LOGI(TAG, "ADC%d Channel[%d] Raw Data: %d", ADC_UNIT_1 + 1, EXAMPLE_ADC1_CHAN0, adc_raw[0][0]);
//         if (do_calibration1_chan0) {
//             ESP_ERROR_CHECK(adc_cali_raw_to_voltage(adc1_cali_chan0_handle, adc_raw[0][0], &voltage[0][0]));
//             ESP_LOGI(TAG, "ADC%d Channel[%d] Cali Voltage: %d mV", ADC_UNIT_1 + 1, EXAMPLE_ADC1_CHAN0, voltage[0][0]);
//             adc_result = voltage[0][0];
//         }
//         vTaskDelay(pdMS_TO_TICKS(1000));
//   }
//   //Tear Down
//     ESP_ERROR_CHECK(adc_oneshot_del_unit(adc1_handle));
//     if (do_calibration1_chan0) {
//         example_adc_calibration_deinit(adc1_cali_chan0_handle);
//     }
// }  

//************************************************************************************************
void gpio_init(void)
{
    gpio_reset_pin(GPIO_NUM_6);
    gpio_reset_pin(GPIO_NUM_7);
    gpio_config_t io_conf = {};
    //disable interrupt
    io_conf.intr_type = GPIO_INTR_DISABLE;
    //set as output mode
    io_conf.mode = GPIO_MODE_OUTPUT;
    //bit mask of the pins that you want to set,e.g.GPIO18/19
    io_conf.pin_bit_mask = GPIO_OUTPUT_PIN_SEL;
    //disable pull-down mode
    io_conf.pull_down_en = 0;
    //disable pull-up mode
    io_conf.pull_up_en = 1;
    //configure GPIO with the given settings
    gpio_config(&io_conf);
    gpio_set_level(GPIO_NUM_6, 0);
    gpio_set_level(GPIO_NUM_7, 0);
}

void gpio_10_init(void)
{
    gpio_config_t io_conf = {};
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.pin_bit_mask = GPIO_INPUT_IO_10;
    io_conf.pull_up_en = 1;
    gpio_config(&io_conf);
    gpio_set_pull_mode(GPIO_INPUT_IO_10, GPIO_PULLUP_ONLY);
}

void gpio_9_init(void)
{
    gpio_config_t io_conf = {};
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pin_bit_mask = GPIO_OUTPUT_PIN_9;
    io_conf.pull_up_en = 0;
    io_conf.pull_down_en = 0;
    gpio_config(&io_conf);
}

// 将字符串转换为大写
void to_upper(char *str) {
    while (*str) {
        *str = toupper((unsigned char)*str);
        str++;
    }
}

// 检查数据中是否包含目标字符串
int contains_command(const char *data, const char *command) {
    char data_upper[256];
    char command_upper[256];

    // 复制并转换data和command为大写
    strncpy(data_upper, data, sizeof(data_upper) - 1);
    data_upper[sizeof(data_upper) - 1] = '\0';
    to_upper(data_upper);

    strncpy(command_upper, command, sizeof(command_upper) - 1);
    command_upper[sizeof(command_upper) - 1] = '\0';
    to_upper(command_upper);

    // 检查大写后的data中是否包含大写后的command
    if (strstr(data_upper, command_upper) != NULL) {
        return 1; // true
    }
    return 0; // false
}

static void echo_task(void *arg)
{
    /* Configure parameters of an UART driver,
     * communication pins and install the driver */
    uart_config_t uart_config = {
        .baud_rate = ECHO_UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    int intr_alloc_flags = 0;

#if CONFIG_UART_ISR_IN_IRAM
    intr_alloc_flags = ESP_INTR_FLAG_IRAM;
#endif

    ESP_ERROR_CHECK(uart_driver_install(ECHO_UART_PORT_NUM, BUF_SIZE * 2, 0, 0, NULL, intr_alloc_flags));
    ESP_ERROR_CHECK(uart_param_config(ECHO_UART_PORT_NUM, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(ECHO_UART_PORT_NUM, ECHO_TEST_TXD, ECHO_TEST_RXD, ECHO_TEST_RTS, ECHO_TEST_CTS));

    int num_commands = sizeof(commands) / sizeof(commands[0]);
    
    // Configure a temporary buffer for the incoming data   
    char *data = (char *) malloc(BUF_SIZE);
    if (data == NULL) {
        ESP_LOGE(TAG, "Failed to allocate memory for UART data");
        return;
    }

    while (1) {
        int len = uart_read_bytes(ECHO_UART_PORT_NUM, data, 15, 100 / portTICK_PERIOD_MS);
        if (len > 0) {
            uart_write_bytes(ECHO_UART_PORT_NUM, data, len);
            data[len] = '\0';
            ESP_LOGI(TAG,"rec data len: %d",len);
            ESP_LOG_BUFFER_HEXDUMP(TAG, data, len, ESP_LOG_INFO);
            for(int i=0; i<num_commands;i++)
            {
                if(contains_command(data, commands[i].command))
                {
                    printf("recv command: %s\n", commands[i].command);
                    if(i == 14){
                        ESP_LOGI(TAG,"Vol Test Command Recv");
                        char data[26]="";
                        sprintf(data,"ADC Test result:%dmV\r\n", adc_result);
                        vTaskDelay(VOL_TEST_DELAY / portTICK_PERIOD_MS);
                        uart_write_bytes(ECHO_UART_PORT_NUM, data, strlen(data));
                    }else if (i == 17){
                        ESP_LOGI(TAG,"read level Test Command Recv");
                        char data[48]="";
                        int level;
                        level = gpio_get_level(GPIO_INPUT_IO_10);
                        sprintf(data,"\r\nCurrent voltage level gpio10:%d\r\n", level);
                        uart_write_bytes(ECHO_UART_PORT_NUM, data, strlen(data));
                    }else if(i == 18){
                        ESP_LOGI(TAG,"LED Test Command Recv");
                        vTaskDelay(2000 / portTICK_PERIOD_MS);
                        if(io_level == 0)
                        {
                           uart_write_bytes(ECHO_UART_PORT_NUM, led_test_pass, strlen(led_test_pass));
                        }else
                        {
                           uart_write_bytes(ECHO_UART_PORT_NUM, led_test_faild, strlen(led_test_faild));
                        }
                    }else if(i == 10){
                        ESP_LOGI(TAG,"gpio9 output 3.3V ");
                        gpio_set_level(GPIO_OUTPUT_IO_9, 1);
                    }else if(i == 11){
                        ESP_LOGI(TAG,"gpio9 output 0V ");
                        gpio_set_level(GPIO_OUTPUT_IO_9, 0);
                    }
                    else
                    { 
                        gpio_set_level(commands[i].gpio_pin, commands[i].gpio_level);
                    }
                    break; // 一旦找到匹配的指令，就停止进一步的检查
                }                
            }
        }
    }
    free(data);
}
        

void app_main(void)
{
    ESP_LOGI(TAG,"app version: V1.0.3");

    gpio_init();

    gpio_10_init();
    gpio_9_init();

    //adc_init();

    //interrupt_io_init();

    xTaskCreate(echo_task, "uart_echo_task", ECHO_TASK_STACK_SIZE, NULL, 10, NULL);

    //xTaskCreate(adc_task, "adc_task", ECHO_TASK_STACK_SIZE, NULL, 10, NULL);
}
