#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include <unistd.h>
// #include <sys/ioctl.h>
#include <sys/types.h>
#include <sys/time.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <time.h>
// #include <endian.h>
// #include <linux/hidraw.h>
#include <ctype.h>
#include <math.h>
#include <unistd.h>

#include <windows.h>

#include "./ExternalLib/CH347DLL.H"

typedef enum _CH347FUNCTYPE {
	FUNC_UART = 0,
	FUNC_SPI_I2C_GPIO,
	FUNC_JTAG_GPIO,
	FUNC_SPI_I2C_JTAG_GPIO,
} CH347FUNCTYPE;

typedef enum _CHIP_TYPE {
	CHIP_CH341 = 0,
	CHIP_CH347T = 1,
	CHIP_CH347F = 2,
	CHIP_CH339W = 3,
	CHIP_CH346C = 4,
} CHIP_TYPE;

struct ch34x {
	int fd;
	char version[100];
	CHIP_TYPE chiptype;
	uint32_t dev_id;
	CH347FUNCTYPE functype;
};

static struct ch34x ch347device = {-1, "", -1, -1, -1};

/*SVF Parse*/
// JTAG硬件操作接口
typedef struct
{
    // 初始化硬件
    void (*init)(void);

    // 设置TRST信号
    bool (*set_trst)(int mode);

    // 设置TMS信号并产生脉冲
    bool (*pulse_tms)(uint8_t tms, int count);

    // 设置TMS并产生TCK脉冲
    bool (*pulse_tck)(int tms, int count, float min_time);

    // 移位操作
    bool (*shift_data)(uint8_t *tdi_data_in, uint8_t *tdo_data_out, int w_len, bool is_dr, bool is_read);
} jtag_hardware_t;

// TAP控制器状态定义
typedef enum
{
    TEST_LOGIC_RESET,
    RUN_TEST_IDLE,
    SELECT_DR_SCAN,
    SELECT_IR_SCAN,
    CAPTURE_DR,
    CAPTURE_IR,
    SHIFT_DR,
    SHIFT_IR,
    EXIT1_DR,
    EXIT1_IR,
    PAUSE_DR,
    PAUSE_IR,
    EXIT2_DR,
    EXIT2_IR,
    UPDATE_DR,
    UPDATE_IR
} TAPState;

// 状态转移表 (TMS=0/TMS=1)
const TAPState STATE_TRANSITIONS[16][2] = {
    {RUN_TEST_IDLE, TEST_LOGIC_RESET}, // TEST_LOGIC_RESET
    {RUN_TEST_IDLE, SELECT_DR_SCAN},   // RUN_TEST_IDLE
    {CAPTURE_DR, SELECT_IR_SCAN},      // SELECT_DR_SCAN
    {CAPTURE_IR, TEST_LOGIC_RESET},    // SELECT_IR_SCAN
    {SHIFT_DR, EXIT1_DR},              // CAPTURE_DR
    {SHIFT_IR, EXIT1_IR},              // CAPTURE_IR
    {SHIFT_DR, EXIT1_DR},              // SHIFT_DR
    {SHIFT_IR, EXIT1_IR},              // SHIFT_IR
    {PAUSE_DR, UPDATE_DR},             // EXIT1_DR
    {PAUSE_IR, UPDATE_IR},             // EXIT1_IR
    {PAUSE_DR, EXIT2_DR},              // PAUSE_DR
    {PAUSE_IR, EXIT2_IR},              // PAUSE_IR
    {SHIFT_DR, UPDATE_DR},             // EXIT2_DR
    {SHIFT_IR, UPDATE_IR},             // EXIT2_IR
    {RUN_TEST_IDLE, SELECT_DR_SCAN},   // UPDATE_DR
    {RUN_TEST_IDLE, SELECT_DR_SCAN}    // UPDATE_IR
};

// 全局状态跟踪
static TAPState current_state = TEST_LOGIC_RESET;
static TAPState endir_state = RUN_TEST_IDLE;
static TAPState enddr_state = RUN_TEST_IDLE;
static double current_freq = 1000000; // 默认1MHz

static bool deal_state_half = false; 
static uint64_t svf_size = 0;

// 计算SVF解析执行进度
static void cal_svf_prosess(uint64_t total_size, uint64_t cur_size)
{
    float prosess = ((float)cur_size / (float)total_size);
    fprintf(stdout, "Curent prosess:[%.2f %%]\r", prosess * 100);
    fflush(stdout);
}

// 将状态字符串转换为枚举值
static TAPState parse_state(const char *str)
{
    const char *states[] = {
        "RESET", "IDLE", "DRSELECT", "IRSELECT",
        "DRCAPTURE", "IRCAPTURE", "DRSHIFT", "IRSHIFT",
        "DREXIT1", "IREXIT1", "DRPAUSE", "IRPAUSE",
        "DREXIT2", "IREXIT2", "DRUPDATE", "IRUPDATE"};

    for (int i = 0; i < 16; i++)
    {
        if (strcasecmp(str, states[i]) == 0)
        {
            return (TAPState)i;
        }
    }
    fprintf(stderr, "Unknown state: %s\n", str);
    return TEST_LOGIC_RESET;
}

// JTAG硬件接口函数实现
void jtag_hw_init(void)
{
    if (!CH347Jtag_INIT(ch347device.fd, 3)) // 默认初始值 3.75MHz
        fprintf(stderr, "Init the jtag clock failed,\n");
}

// RUNTEST 函数实现
bool jtag_pulse_tck(int tms, int count, float min_time)
{
    uint32_t i = 0;
    uint32_t nb8 = 0; 
    uint32_t nb1 = 0;
    ULONG cmd_length = 3;
    uint8_t cmd_pack[32] = "";
    if (count > 0) {
        nb8 = count / 8;
        nb1 = count % 8;
        uint8_t *value_ptr = (uint8_t *)calloc(nb8, 1);
        if (value_ptr) {
            if (nb8) {
                // 按字节下发时钟信号
                if (!CH347Jtag_IoScanT(ch347device.fd, value_ptr, nb8 * 8, false, false)) 
                    fprintf(stderr, "%d %s command failed.\n", __LINE__, __func__);
            }

            cmd_pack[0] = 0xD1;
            cmd_pack[1] = (nb1 * 2) + 1;
            cmd_pack[2] = 0;
            for (i = 0; i < nb1; i++) {
                cmd_pack[cmd_length++] = 0;
                cmd_pack[cmd_length++] = 1;
            }
            cmd_pack[cmd_length++] = 0;

            // 不足1字节数据换用协议组包方式下发
            if (!CH347WriteData(ch347device.fd, cmd_pack, &cmd_length))
                fprintf(stderr, "%d %s command failed.\n", __LINE__, __func__);
        }
        free(value_ptr);
    } else if (min_time > 0) {
        Sleep(min_time);
    }
   
    return true;
}

// JTAG 状态切换函数
bool jtag_pulse_tms(uint8_t tms, int count)
{
    if (!CH347Jtag_TmsChange(ch347device.fd, &tms, count, 0))
        fprintf(stderr, "%s command failed.\n", __func__);

    return true;
}

// 使用TAP状态复位机制
bool jtag_set_trst(int mode)
{
    return true;
}

// JTAG SHIFT-IR/DR 读写操作
bool jtag_shift_data(uint8_t *tdi_data_in, uint8_t *tdo_data_out, int w_len, bool is_dr, bool is_read)
{
    uint8_t tms_value = 0;
    uint8_t result = 0;
    uint32_t step = 0;

    // 执行移位操作
    result = CH347Jtag_IoScan(ch347device.fd, tdi_data_in, w_len, is_read);
    if (!result) {
        fprintf(stderr, "%s command failed.\n", __func__);
        return false;
    }

    if (is_read)
        memcpy(tdo_data_out, tdi_data_in, ((w_len + 7) / 8));

    // CH347Jtag_IoScan 函数执行后会自动切换状态到EXIT_IR/DR，此处需要单独更新全局TAP状态
    if (is_dr)
        current_state = EXIT1_DR;
    else
        current_state = EXIT1_IR;

    return result;
}

// 创建硬件接口实例
jtag_hardware_t jtag_hw = {
    .init = jtag_hw_init,
    .pulse_tck = jtag_pulse_tck,
    .pulse_tms = jtag_pulse_tms,
    .set_trst = jtag_set_trst,
    .shift_data = jtag_shift_data
};

// 状态转移函数
static bool goto_state(TAPState target)
{
    if (current_state == target)
        return true;

    // 寻找最短TMS序列
    uint8_t path[16] = {0};
    int path_len = 0;

    bool visited[16] = {false};
    TAPState queue[16] = {0};
    int parent[16] = {-1};
    uint8_t tms_val[16] = {0};
    uint8_t tms_val_store = 0;
    int front = 0, rear = 0;

    queue[rear++] = current_state;
    visited[current_state] = true;

    while (front < rear)
    {
        TAPState s = queue[front++];

        if (s == target)
        {
            // 回溯路径
            int state_idx = s;
            while (state_idx != current_state)
            {
                path[path_len++] = tms_val[state_idx];
                state_idx = parent[state_idx];
            }
            // 反转路径
            for (int i = 0; i < path_len / 2; i++)
            {
                uint8_t tmp = path[i];
                path[i] = path[path_len - 1 - i];
                path[path_len - 1 - i] = tmp;
            }
            break;
        }

        for (uint8_t tms = 0; tms < 2; tms++)
        {
            TAPState next = STATE_TRANSITIONS[s][tms];
            if (!visited[next])
            {
                visited[next] = true;
                queue[rear++] = next;
                parent[next] = s;
                tms_val[next] = tms;
            }
        }
    }

    // 执行状态转移
    for (int i = 0; i < path_len; i++)
    {
        tms_val_store |=( path[i] << i);
    }

    if (!jtag_hw.pulse_tms(tms_val_store, path_len))
    {
        fprintf(stderr, "State transition failed at step %02x\n", tms_val_store);
        return false;
    }

    current_state = target;
    return true;
}

// 解析SVF单行获取后的文件内容
static uint8_t *parse_svf_hex(const char *str, uint32_t length, uint32_t *out_bytes)
{
    // 计算需要的字节数
    *out_bytes = (length + 7) / 8;
    uint8_t *data = calloc(*out_bytes, 1);
    if (!data || !str || !*str) {
        return data;
    }

    // 清理输入字符串 (移除括号和空格)
    char *cleaned = calloc(strlen(str) + 1, 1);
    const char *p = str;
    char *q = cleaned;
    while (*p) {
        if (*p == '(' || *p == ')' || isspace((unsigned char)*p)) {
            p++;
            continue;
        }
        *q++ = toupper((unsigned char)*p++);
    }
    *q = 0;
    size_t hex_len = strlen(cleaned);
    
    if (hex_len == 0) {
        free(cleaned);
        return data;
    }

    // 计算需要的半字节数(total_nibbles)
    size_t total_nibbles = (length + 3) / 4;
    size_t leading_zeros = 0;

    // 处理字符串长度
    if (hex_len > total_nibbles) {
        // 截取右侧（低位）部分
        memmove(cleaned, cleaned + (hex_len - total_nibbles), total_nibbles);
        cleaned[total_nibbles] = 0;
        hex_len = total_nibbles;
    } else if (hex_len < total_nibbles) {
        // 左侧（高位）补零
        leading_zeros = total_nibbles - hex_len;
        memmove(cleaned + leading_zeros, cleaned, hex_len + 1);
        memset(cleaned, '0', leading_zeros);
        hex_len = total_nibbles;
    }

    // 从右向左处理字符（低位优先）
    int byte_index = 0;
    int char_index = hex_len - 1;  // 从字符串末尾开始
    int bit_count = 0;             // 已处理的位数

    while (char_index >= 0 && bit_count < length) {
        char c = cleaned[char_index--];
        uint8_t nibble = (c >= 'A') ? (c - 'A' + 10) : (c - '0');
        int bits_to_process = (length - bit_count) > 4 ? 4 : (length - bit_count);
        
        // 处理当前半字节的每一位
        for (int i = 0; i < bits_to_process; i++) {
            int bit_pos = bit_count % 8;
            int byte_pos = byte_index + (bit_count / 8);
            
            if (byte_pos >= *out_bytes) break;
            
            // 设置当前位
            if (nibble & (1 << i)) {
                data[byte_pos] |= (1 << bit_pos);
            }
            bit_count++;
        }
    }

    free(cleaned);
    return data;
}

// 流式解析SVF数据
static uint8_t *parse_svf_hex_stream(FILE* svf_file, const char* initial, uint32_t length, 
                             uint32_t *out_bytes, int *line_num, long *end_position)
{
    // 计算需要的字节数
    *out_bytes = (length + 7) / 8;
    uint8_t *data = calloc(*out_bytes, 1);
    if (!data) {
        return NULL;
    }

    // 保存当前文件位置
    long start_pos = ftell(svf_file);
    if (start_pos == -1) {
        free(data);
        return NULL;
    }

    // 创建临时缓冲区
    size_t max_chars = (length + 3) / 4 + 2;
    char *buffer = malloc(max_chars + 1);
    if (!buffer) {
        free(data);
        return NULL;
    }

    size_t buffer_index = 0;
    const char *p = initial;
    bool in_parenthesis = false;
    bool data_complete = false;

    // 处理初始字符串
    while (*p && buffer_index < max_chars) {
        if (deal_state_half)
            break;

        if (*p == '(') {
            in_parenthesis = true;
            p++;
            continue;
        }
        
        if (in_parenthesis && *p == ')') {
            data_complete = true;
            p++;
            break;
        }
        
        if (isxdigit(*p)) {
            buffer[buffer_index++] = toupper(*p);
        }
        p++;
    }
    
    int exit_lenth = 0;
    *end_position = ftell(svf_file);
    cal_svf_prosess(svf_size, *end_position);
    // 跨行数据处理
    if (!data_complete && buffer_index < max_chars) {
        char line[4096];
        while (fgets(line, sizeof(line), svf_file) && buffer_index < max_chars) {
            int index = 0;
            (*line_num)++;
            p = line;
            while (*p && buffer_index < max_chars) {
                if (in_parenthesis && (*p == ')')) {
                    data_complete = true;
                    if ((p - line) < strlen(line))
                        deal_state_half = true;
                    else
                        deal_state_half = false;
                    exit_lenth = strlen(line) - (p - line);
                    p++;
                    break;
                }
               
                if (isxdigit(*p)) {
                    buffer[buffer_index++] = toupper(*p);
                }
                p++;
            }

            if (data_complete) {
                break;
            }
        }
    }

    buffer[buffer_index] = '\0';
    // 记录文件结束位置
    *end_position = ftell(svf_file);
    if (*end_position == -1) {
        free(buffer);
        free(data);
        return NULL;
    }
    if (deal_state_half)
        *end_position -= exit_lenth;
    
    // 解析十六进制数据
    size_t hex_len = buffer_index;
    size_t total_nibbles = (length + 3) / 4;
    size_t leading_zeros = 0;

    // 处理字符串长度
    if (hex_len > total_nibbles) {
        // 截取右侧（低位）部分
        memmove(buffer, buffer + (hex_len - total_nibbles), total_nibbles);
        buffer[total_nibbles] = '\0';
        hex_len = total_nibbles;
    } else if (hex_len < total_nibbles) {
        // 左侧（高位）补零
        leading_zeros = total_nibbles - hex_len;
        memmove(buffer + leading_zeros, buffer, hex_len + 1);
        memset(buffer, '0', leading_zeros);
        hex_len = total_nibbles;
    }

    // 从右向左处理字符（低位优先）
    int byte_index = 0;
    int char_index = hex_len - 1;  // 从字符串末尾开始
    int bit_count = 0;             // 已处理的位数

    while (char_index >= 0 && bit_count < length) {
        char c = buffer[char_index--];
        uint8_t nibble = (c >= 'A') ? (c - 'A' + 10) : (c - '0');
        int bits_to_process = (length - bit_count) > 4 ? 4 : (length - bit_count);
        
        // 处理当前半字节的每一位
        for (int i = 0; i < bits_to_process; i++) {
            int bit_pos = bit_count % 8;
            int byte_pos = bit_count / 8;
            
            if (byte_pos >= *out_bytes) break;
            
            // 设置当前位
            if (nibble & (1 << i)) {
                data[byte_pos] |= (1 << bit_pos);
            }
            bit_count++;
        }
    }

    free(buffer);
    return data;
}

// 比较TDO数据 (掩码校验)
static bool compare_tdo(const uint8_t *tdo_actual, const uint8_t *tdo_expected,
                        const uint8_t *mask, uint32_t length)
{
    if (!tdo_expected || !mask) return true;

    uint32_t bytes = (length + 7) / 8;
    for (uint32_t i = 0; i < bytes; i++) {
        uint8_t m = mask[i];
        uint8_t e = tdo_expected[i];
        uint8_t a = tdo_actual[i];
        
        // 处理最后字节的无效位
        if (i == bytes - 1 && (length % 8 != 0)) {
            uint8_t bit_mask = 0xFF << (8 - (length % 8));
            m &= bit_mask;
            e &= bit_mask;
            a &= bit_mask;
        }
        
        if ((a & m) != (e & m)) {
            fprintf(stderr, "TDO mismatch at byte %u: actual=0x%02X, expected=0x%02X, mask=0x%02X\n",
                    i, a, e, m);
            return false;
        }
    }
    return true;
}


// SVF主解析函数
bool parse_svf(FILE *svf_file)
{
    char line[1024];
    int line_num = 0;

    while (fgets(line, sizeof(line), svf_file)) {
        line_num++;
        line[strcspn(line, "\n")] = 0;
        if (!line[0] || line[0] == '!' || line[0] == '/') continue;
        
        char *cmd = strtok(line, " \t");
        if (!cmd) continue;

        // 保存当前文件位置
        long current_pos = ftell(svf_file);
        if (current_pos == -1) {
            fprintf(stderr, "Line %d: Error getting file position\n", line_num);
            return false;
        }

        // STATE指令
        if (strcasecmp(cmd, "STATE") == 0) {
            char *state_str = strtok(NULL, " \t;");
            if (!state_str) {
                fprintf(stderr, "Line %d: Missing state\n", line_num);
                continue;
            }
            TAPState target = parse_state(state_str);
            if (!goto_state(target)) {
                fprintf(stderr, "Line %d: State transition failed\n", line_num);
                return false;
            }
        }
        // FREQUENCY指令
        else if (strcasecmp(cmd, "FREQUENCY") == 0) {
            char *freq_str = strtok(NULL, " \t;");
            if (!freq_str) {
                fprintf(stderr, "Line %d: Missing frequency\n", line_num);
                continue;
            }
            current_freq = atof(freq_str);
            char *unit = strtok(NULL, " \t;");
            if (unit) {
                if (strcasecmp(unit, "KHZ") == 0) current_freq *= 1000;
                else if (strcasecmp(unit, "MHZ") == 0) current_freq *= 1000000;
            }
            printf("Frequency set to %.1f Hz\n", current_freq);
        }
        // TRST指令
        else if (strcasecmp(cmd, "TRST") == 0) {
            char *mode = strtok(NULL, " \t;");
            if (!mode) {
                fprintf(stderr, "Line %d: Missing TRST mode\n", line_num);
                continue;
            }
            int trst_val = 0;
            if (strcasecmp(mode, "ON") == 0) trst_val = 1;
            else if (strcasecmp(mode, "OFF") == 0) trst_val = 0;
            else if (strcasecmp(mode, "Z") == 0) trst_val = 2;
            if (!jtag_hw.set_trst(trst_val)) {
                fprintf(stderr, "Line %d: TRST failed\n", line_num);
                return false;
            }
        }
        // SIR/SDR指令
        else if (strcasecmp(cmd, "SIR") == 0 || strcasecmp(cmd, "SDR") == 0) {
            bool is_ir = (cmd[1] == 'I' || cmd[1] == 'i');
            char *len_str = strtok(NULL, " \t");
            if (!len_str || !isdigit(len_str[0])) {
                fprintf(stderr, "Line %d: Missing length\n", line_num);
                continue;
            }
            uint32_t length = atoi(len_str);
            
            uint8_t *tdi = NULL, *tdo_expected = NULL, *mask = NULL;
            uint32_t tdi_bytes = 0, tdo_bytes = 0, mask_bytes = 0;
            bool has_tdo = false, has_mask = false;
            
            // 恢复文件位置
            if (fseek(svf_file, current_pos, SEEK_SET) != 0) {
                fprintf(stderr, "Line %d: Error seeking file\n", line_num);
                return false;
            }

            // 解析参数
            char *token;
            while ((token = strtok(NULL, " \t"))) {
                if (token[0] == ';') break;
                // printf("Processing token: [%d] %s\n", line_num, token);
                if (strcasecmp(token, "TDI") == 0) {
                    // printf("Found TDI token [%d].\n", line_num);
                    char *data_str = strtok(NULL, " \t;");
                    long end_pos;
                    tdi = parse_svf_hex_stream(svf_file, data_str, length, &tdi_bytes, &line_num, &end_pos);
                    if (!tdi) {
                        fprintf(stderr, "Line %d: Failed to parse TDI data\n", line_num);
                        return false;
                    }
                    // 设置文件位置到数据结束处
                    if (fseek(svf_file, end_pos-1, SEEK_SET) != 0) {
                        fprintf(stderr, "Line %d: Error seeking after TDI data\n", line_num);
                        free(tdi);
                        return false;
                    }
                    // 获取当前未完成的单行数据便于寻找token解析命令
                    if (deal_state_half) {
                        fgets(line, sizeof(line), svf_file);
                        token = strtok(line, " \t");
                        // printf("Continuing after TDI, next token: [%d] %s\n", line_num, token ? token : "NULL");
                        deal_state_half = false;
                        if (!token) continue;
                    }
                }
                else if (strcasecmp(token, "TDO") == 0) {
                    // printf("Found TDO token [%d].\n", line_num);
                    char *data_str = strtok(NULL, " \t;");
                    long end_pos;
                    tdo_expected = parse_svf_hex_stream(svf_file, data_str, length, &tdo_bytes, &line_num, &end_pos);
                    if (!tdo_expected) {
                        fprintf(stderr, "Line %d: Failed to parse TDO data\n", line_num);
                        if (tdi) free(tdi);
                        return false;
                    }
                    has_tdo = true;
                    // 设置文件位置到数据结束处
                    if (fseek(svf_file, end_pos-1, SEEK_SET) != 0) {
                        fprintf(stderr, "Line %d: Error seeking after TDO data\n", line_num);
                        free(tdi);
                        free(tdo_expected);
                        return false;
                    }
                    if (deal_state_half) {
                        fgets(line, sizeof(line), svf_file);
                        token = strtok(line, " \t");
                        // printf("Continuing after TDO, next token: [%d] %s\n", line_num, token ? token : "NULL");
                        deal_state_half = false;
                        if (!token) continue;
                    }
                }
                else if (strcasecmp(token, "MASK") == 0) {
                    // printf("Found MASK token [%d].\n", line_num);
                    char *data_str = strtok(NULL, " \t;");
                    long end_pos;
                    mask = parse_svf_hex_stream(svf_file, data_str, length, &mask_bytes, &line_num, &end_pos);
                    if (!mask) {
                        fprintf(stderr, "Line %d: Failed to parse MASK data\n", line_num);
                        if (tdi) free(tdi);
                        if (tdo_expected) free(tdo_expected);
                        return false;
                    }
                    has_mask = true;
                    deal_state_half = false;
                    // MASK 文件结束，不需要进行偏移处理
                }
            }
            
            // 检查参数
            if (has_tdo != has_mask) {
                fprintf(stderr, "Line %d: TDO and MASK must be used together\n", line_num);
                if (tdi) free(tdi);
                if (tdo_expected) free(tdo_expected);
                if (mask) free(mask);
                continue;
            }
            
            // 进入移位状态
            TAPState shift_state = is_ir ? SHIFT_IR : SHIFT_DR;
            if (!goto_state(shift_state)) {
                if (tdi) free(tdi);
                if (tdo_expected) free(tdo_expected);
                if (mask) free(mask);
                return false;
            }
            
            uint8_t *tdo_actual = (has_tdo && has_mask) ? calloc(tdo_bytes, 1) : NULL;
            bool need_read = (tdo_actual != NULL);
            
            if (!jtag_hw.shift_data(tdi, tdo_actual, length, !is_ir, need_read)) {
                fprintf(stderr, "Line %d: Shift failed\n", line_num);
                if (tdi) free(tdi);
                if (tdo_expected) free(tdo_expected);
                if (mask) free(mask);
                if (tdo_actual) free(tdo_actual);
                return false;
            }
            
            // 验证TDO
            if (need_read && !compare_tdo(tdo_actual, tdo_expected, mask, length)) {
                fprintf(stderr, "Line %d: TDO verification failed\n", line_num);
                if (tdi) free(tdi);
                if (tdo_expected) free(tdo_expected);
                if (mask) free(mask);
                if (tdo_actual) free(tdo_actual);
                return false;
            }
            
            // 清理内存
            if (tdi) free(tdi);
            if (tdo_expected) free(tdo_expected);
            if (mask) free(mask);
            if (tdo_actual) free(tdo_actual);
            
            // 转移到结束状态
            TAPState end_state = is_ir ? endir_state : enddr_state;
            if (!goto_state(end_state)) {
                return false;
            }
        }
        // ENDIR/ENDDR指令
        else if (strcasecmp(cmd, "ENDIR") == 0) {
            char *state_str = strtok(NULL, " \t;");
            if (state_str) endir_state = parse_state(state_str);
        }
        else if (strcasecmp(cmd, "ENDDR") == 0) {
            char *state_str = strtok(NULL, " \t;");
            if (state_str) enddr_state = parse_state(state_str);
        }
        // RUNTEST指令
        else if (strcasecmp(cmd, "RUNTEST") == 0) {
            char *count_str = strtok(NULL, " \t");
            if (strcasecmp(count_str, "IDLE") == 0) {
                if (!goto_state(RUN_TEST_IDLE)) 
                    return false;
                count_str = strtok(NULL, " \t");
            } else if (strcasecmp(count_str, "RESET") == 0) {
                if (!goto_state(TEST_LOGIC_RESET))
                    return false;
                count_str = strtok(NULL, " \t");
            } else {
                if (!goto_state(RUN_TEST_IDLE))
                    return false;
            }

            if (!count_str) continue;

            // cal_svf_prosess(svf_size, ftell(svf_file));

            int run_count = atoi(count_str);
            char *unit = strtok(NULL, " \t;");
            
            // if (!goto_state(RUN_TEST_IDLE)) {
            //     return false;
            // }
            
            if (unit && (strcasecmp(unit, "TCK") == 0)) {
                jtag_hw.pulse_tck(0, run_count, 0);
                // printf("Pulse TCK runcount: %d.\n", run_count);

                char *time_str = strtok(NULL, " \t");
                if (time_str) {
                    float time_val = atof(time_str);
                    char *time_unit = strtok(NULL, " \t;");

                    if (time_unit) {
                        float min_time = 0.0f;

                        // 根据时间单位进行转换
                        if (strcasecmp(time_unit, "SEC") == 0) {
                            min_time = time_val * 1000.0f; // 秒转毫秒
                        } else if (strcasecmp(time_unit, "MS") == 0) {
                            min_time = time_val; // 毫秒
                        } else if (strcasecmp(time_unit, "US") == 0) {
                            min_time = time_val / 1000.0f; // 微秒转毫秒
                        }

                        if (min_time > 0) {
                            printf("Additional wait time: %.6f sec (%.2f ms).\n", time_val, min_time);
                            jtag_hw.pulse_tck(0, 0, min_time);
                        }
                    }
                }
            } else {
                float min_time = atof(count_str) * 1000.0f; // 假设单位为ms
                printf("Time to wait....[%.2f ms].\n", min_time);
                jtag_hw.pulse_tck(0, 0, min_time);
            }
        }
        // 未知指令
        else {
            fprintf(stderr, "Line %d: Unknown command '%s'\n", line_num, cmd);
            fflush(stderr);
            // break;
        }
    }
    return true;
}

void ch347_jtag_runtest(uint32_t tck)
{
    uint32_t i = 0;
    uint32_t nb8 = tck / 8;
    uint32_t nb1 = tck % 8;
    ULONG cmd_length = 3;
    uint8_t cmd_pack[32] = "";
    uint8_t *value_ptr = (uint8_t *)calloc(nb8, 1);

    if (value_ptr) {
		// Process clock by byte
        if (!CH347Jtag_IoScanT(ch347device.fd, value_ptr, nb8, false, false)) 
            fprintf(stderr, "%s command failed.\n", __func__);

        cmd_pack[0] = 0xD1;
        cmd_pack[1] = (nb1 * 2) + 1;
        cmd_pack[2] = 0;
        for (i = 0; i < nb1; i++) {
            cmd_pack[cmd_length++] = 0;
            cmd_pack[cmd_length++] = 1;
        }
        cmd_pack[cmd_length++] = 0;

		// The bits outside of the byte are distributed using packet grouping
		if (!CH347WriteData(ch347device.fd, cmd_pack, &cmd_length))
			fprintf(stderr, "%s command failed.\n", __func__);
    }
}

// 兼容参考函数
bool ch347_jatg_write_read_sdr(char *writeBuf, uint32_t writeLength, char * readBuf, uint32_t * readLength)
{
	uint8_t tms_value = 0;
	uint8_t result = 0;
	bool is_read = false;

    // IDLE-->Select DR-->Select DR
    //      1           0           
    tms_value = 0x01;
	result = CH347Jtag_TmsChange(ch347device.fd, &tms_value, 2, 0);	// Tap state change
    if (!result) {
        fprintf(stderr, "%s command failed.\n", __func__);
        return -1;
    }

	if (*readLength > 0)
		is_read = true;
	else 
		is_read = false;

	result = CH347Jtag_IoScan(ch347device.fd, writeBuf, writeLength, is_read);
	if (!result) {
		fprintf(stderr, "%s command failed.\n", __func__);
        return -1;
	}

	if (is_read)
		memcpy(readBuf, writeBuf, writeLength);

	// Exit-DR-->Update DR-->Run-Test or Idle
    //         1           0  
    tms_value = 0x01;
	result = CH347Jtag_TmsChange(ch347device.fd, &tms_value, 2, 0); // Tap state change
    if (!result) {
        fprintf(stderr, "%s command failed.\n", __func__);
        return -1;
    }

	return result;
}

// 兼容参考函数
bool ch347_jatg_write_read_sir(char *writeBuf, uint32_t writeLength, char * readBuf, uint32_t * readLength)
{
	uint8_t tms_value = 0;
	uint8_t result = 0;
	bool is_read = false;
	/* JTAG Read/Write Operation Example */
    // IDLE-->Select DR-->Select IR-->Capture IR-->Shift-IR
    //      1           1           0           0
    tms_value = 0x03;
	result = CH347Jtag_TmsChange(ch347device.fd, &tms_value, 4, 0);
    if (!result) {
        fprintf(stderr, "%s command failed.\n", __func__);
        return -1;
    }

	if (*readLength > 0)
		is_read = true;
	else 
		is_read = false;

	result = CH347Jtag_IoScan(ch347device.fd, writeBuf, writeLength, is_read);
	if (!result) {
		fprintf(stderr, "%s command failed.\n", __func__);
        return -1;
	}

	if (is_read)
		memcpy(readBuf, writeBuf, writeLength);

	// Exit-IR-->Update IR-->Run-Test or Idle
    //         1           0           
    tms_value = 0x01;
	result = CH347Jtag_TmsChange(ch347device.fd, &tms_value, 2, 0);
    if (!result) {
        fprintf(stderr, "%s command failed.\n", __func__);
        return -1;
    }

	return result;
}
#if 0 // Linux
bool Show_DevMsg(char *pathname)
{
	unsigned char buf[256];
	int ret;
	int i;
	struct hidraw_devinfo info;
	uint16_t vendor, product;
	CHIP_TYPE chiptype;

	printf("Library version: %s\n", CH347GetLibInfo());

	if (strstr(pathname, "tty")) {
		printf("Device operating has function [UART].\n");
		ch347device.functype = FUNC_UART;
	} else if (strstr(pathname, "hidraw")) {
		/* Get Raw Name */
		ret = ioctl(ch347device.fd, HIDIOCGRAWNAME(256), buf);
		if (ret < 0) {
			perror("HIDIOCGRAWNAME");
			goto exit;
		} else
			printf("Raw Name: %s\n", buf);

		/* Get Raw Info */
		ret = ioctl(ch347device.fd, HIDIOCGRAWINFO, &info);
		if (ret < 0) {
			perror("HIDIOCGRAWINFO");
			goto exit;
		} else {
			printf("Raw Info:\n");
			printf("\tvendor: 0x%04hx\n", info.vendor);
			printf("\tproduct: 0x%04hx\n", info.product);
		}

		if (info.vendor == 0x1a86) {
			if (info.product == 0x55dc)
				ch347device.chiptype = CHIP_CH347T;
			else if (info.product == 0x55e5)
				ch347device.chiptype = CHIP_CH347F;
			else {
				printf("Current HID device PID is not CH347.\n");
				return -1;
			}
		} else {
			printf("Current HID device VID is not CH347.\n");
			return -1;
		}

		/* Get Physical Location */
		ret = ioctl(ch347device.fd, HIDIOCGRAWPHYS(256), buf);
		if (ret < 0) {
			perror("HIDIOCGRAWPHYS");
			goto exit;
		} else
			printf("Raw Phys: %s\n", buf);

		if (ch347device.chiptype == CHIP_CH347T) {
			if (strstr(buf, "input0")) {
				ch347device.functype = FUNC_UART;
				printf("Device operating has function [UART].\n");
			} else {
				ch347device.functype = FUNC_SPI_I2C_GPIO;
				printf("Device operating has function [SPI+I2C+GPIO].\n");
			}
		} else {
			if (strstr(buf, "input0")) {
				ch347device.functype = FUNC_UART;
				printf("Device operating has function [UART].\n");
			} else if (strstr(buf, "input2")) {
				ch347device.functype = FUNC_UART;
				printf("Device operating has function [UART].\n");
			} else {
				ch347device.functype = FUNC_SPI_I2C_GPIO;
				printf("Device operating has function [SPI+I2C+JTAG+GPIO].\n");
			}
		}
	} else if (strstr(pathname, "ch34x_pis")) {
		/* Get Driver Version */
		ret = CH34x_GetDriverVersion(ch347device.fd,
					     ch347device.version);
		if (ret == false) {
			printf("CH34x_GetDriverVersion error.\n");
			goto exit;
		}
		printf("Driver version: %s\n", ch347device.version);

		/* Get Chip Type */
		ret = CH34x_GetChipType(ch347device.fd,
					&ch347device.chiptype);
		if (ret == false) {
			printf("CH34x_GetChipType error.\n");
			goto exit;
		}
		if (ch347device.chiptype == CHIP_CH341) {
			printf("Current chip operating is CH341, please use ch341_demo.\n");
			goto exit;
		}

		/* Get Device ID */
		ret = CH34X_GetDeviceID(ch347device.fd,
					&ch347device.dev_id);
		if (ret == false) {
			printf("CH34X_GetDeviceID error.\n");
			goto exit;
		}
		vendor = ch347device.dev_id;
		product = ch347device.dev_id >> 16;
		printf("Vendor ID: 0x%4x, Product ID: 0x%4x\n", vendor,
		       product);
		if (product == 0x55db) {
			ch347device.functype = FUNC_SPI_I2C_GPIO;
			printf("Device operating has function [SPI+I2C+GPIO].\n");
		} else if (product == 0x55dd) {
			ch347device.functype = FUNC_JTAG_GPIO;
			printf("Device operating has function [JTAG+GPIO].\n");
		} else if (product == 0x55de || product == 0x55e7) {
			ch347device.functype = FUNC_SPI_I2C_JTAG_GPIO;
			printf("Device operating has function [SPI+I2C+JTAG+GPIO].\n");
		}
	}
	return true;

exit:
	return false;
}
#endif 

int main(int argc, char *argv[])
{
	bool ret;
	char choice, ch;
    struct stat svf_file_stat;

	if (argc != 3) {
		printf("Usage: sudo %s [index] <svf_file>\n", argv[0], argv[1]);
		return -1;
	}

	// 打开设备
	if (CH347OpenDevice(atoi(argv[1])) == INVALID_HANDLE_VALUE) {
		printf("CH347OpenDevice false.\n");
		return -1;
	} 
    ch347device.fd = atoi(argv[1]);
	printf("Open device %s succeed, fd: %d\n", argv[1],
	       ch347device.fd);

	sleep(1);

	ret = CH347SetTimeout(ch347device.fd, 2000, 2000);
	if (ret == false) {
		printf("CH34xSetTimeout false.\n");
		return -1;
	}

    if (stat(argv[2], &svf_file_stat) == -1) {
        fprintf(stderr, "Get the svf file stat failed.\n");
        return -1;
    }

    // 获取文件长度
    svf_size = svf_file_stat.st_size;

    FILE *svf = fopen(argv[2], "r");
    if (!svf)
    {
        perror("Error opening SVF file");
        return EXIT_FAILURE;
    }

    // 初始化硬件
    jtag_hw.init();

    // 初始化JTAG状态
    jtag_hw.set_trst(1);        // 激活复位
    jtag_hw.pulse_tck(0, 5, 0); // 5个时钟周期确保复位
    //jtag_hw.set_trst(0);        // 释放复位
    current_state = TEST_LOGIC_RESET;
    
    // 解析并执行SVF文件
    if (!parse_svf(svf))
    {
        fprintf(stderr, "SVF execution failed\n");
        fclose(svf);
        return EXIT_FAILURE;
    }
    
    fclose(svf);
    printf("SVF executed successfully\n");
    
	// 关闭设备
	if (CH347CloseDevice(ch347device.fd)) {
		printf("Close device succeed.\n");
	}

	return 0;
}
