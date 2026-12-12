#include "TLL_command.h"

// ָ�����С����
#define COMMAND_MIN_LENGTH 4

// ѭ����������С
#define BUFFER_SIZE 128
// ѭ��������
uint8_t buffer[BUFFER_SIZE];
// ѭ��������������
uint8_t read_pos = 0;
// ѭ��������д����
uint8_t write_pos = 0;


// ----- N10 �״�Э��ר������ -----
#define N10_HEADER_0   0xA5    // N10 实测帧头字节1 (A5 5A 3A)���滻Ϊ��� N10 �״��ͷ�� 1 �ֽ�
#define N10_HEADER_1   0x5A    // N10 实测帧头字节2���滻Ϊ��� N10 �״��ͷ�� 2 �ֽ�
#define N10_PACKET_LEN 58      // N10 һ���̶� 58 ���ֽ�


//-------------------------------------------------------------------------------------------------------------------
//  @brief              按长度推进环形缓冲区读索引
//  @return            /
//  @param             length 数据长度（字节）
//  @Sample usage:     Command_AddReadIndex(length);
//------------------------------------------------------------------------------------------------------------------
void Command_AddReadIndex(uint8_t length) {
    read_pos += length;
    read_pos %= BUFFER_SIZE;
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              读取环形缓冲区指定位置的字节
//  @return            读取的字节
//  @param             i 要读取的位置索引
//  @Sample usage:     Command_Read(i);
//------------------------------------------------------------------------------------------------------------------
uint8_t Command_Read(uint8_t i) {
    uint8_t index = i % BUFFER_SIZE;
    return buffer[index];
}


//-------------------------------------------------------------------------------------------------------------------
//  @brief     ����δ���������ݳ���
//  @return    δ���������ݳ���
//  @retval 	 0 ������Ϊ��
//  @retval    1~BUFFER_SIZE-1 δ���������ݳ���
//  @retval    BUFFER_SIZE ����������
//  @Sample usage: 
//------------------------------------------------------------------------------------------------------------------- 
//uint8_t Command_GetLength() {
//  // ����������д����ʱ��������Ϊ��
//  if (read_pos == write_pos) {
//    return 0;
//  }
//  // �������������,����BUFFER_SIZE
//  if (write_pos + 1 == read_pos || (write_pos == BUFFER_SIZE - 1 && read_pos == 0)) {
//    return BUFFER_SIZE;
//  }
//  // ���������δ��,����δ���������ݳ���
//  if (read_pos <= write_pos) {
//    return write_pos - read_pos;
//  } else {
//    return BUFFER_SIZE - read_pos + write_pos;
//  }
//-------------------------------------------------------------------------------------------------------------------
//  @brief              获取环形缓冲区中未读取的数据量
//  @return            待取字节数
//  @param             /
//  @Sample usage:     Command_GetLength();
//------------------------------------------------------------------------------------------------------------------
uint8_t Command_GetLength() 
{
    return (write_pos + BUFFER_SIZE - read_pos) % BUFFER_SIZE;
}


//-------------------------------------------------------------------------------------------------------------------
//  @brief              获取环形缓冲区剩余空间
//  @return            剩余字节数
//  @param             /
//  @Sample usage:     Command_GetRemain();
//------------------------------------------------------------------------------------------------------------------
uint8_t Command_GetRemain() 
{
    return BUFFER_SIZE - Command_GetLength();
}


//-------------------------------------------------------------------------------------------------------------------
//  @brief              将数据写进环形缓冲区
//  @return            写入字节数，空间不足返回 0
//  @param             data 待写入的字节数据
//  @param             length 数据长度（字节）
//  @Sample usage:     Command_Write(data, length);
//------------------------------------------------------------------------------------------------------------------
uint8_t Command_Write(uint8_t *data, uint8_t length) {
    // ������������� ��д������ ����0
    if (Command_GetRemain() < length)
    {
        return 0;
    }
    // ʹ��memcpy����������д�뻺����
    if (write_pos + length < BUFFER_SIZE)
    {
        memcpy(buffer + write_pos, data, length);
        write_pos += length;
    }
    else
    {
        uint8_t first_len = BUFFER_SIZE - write_pos;
        memcpy(buffer + write_pos, data, first_len);
        memcpy(buffer, data + first_len, length - first_len);
        write_pos = length - first_len;
    }
    return length;
}


//-------------------------------------------------------------------------------------------------------------------
//  @brief              查找并取出一个完整的 N10 数据帧
//  @return            取得的帧长度，未取到返回 0
//  @param             command 提取帧的输出缓冲区
//  @Sample usage:     Command_GetCommand(command);
//------------------------------------------------------------------------------------------------------------------
uint8_t Command_GetCommand(uint8_t *command) {
    while (1) {
        // 1. ����������ڵ����ݲ��� 58 ���ֽڣ�˵������һ����ֱ���˳��ȴ�
        if (Command_GetLength() < N10_PACKET_LEN)
        {
            return 0;
        }

        // 2. Ѱ�� N10 ���е�˫�ֽڰ�ͷ (HEADER_0 �� HEADER_1)
        if (Command_Read(read_pos) != N10_HEADER_0 ||
            Command_Read(read_pos + 1) != N10_HEADER_1)
        {
            // ���˫��ͷ��ƥ�䣬˵����������/��λ��������ǰ 1 ���ֽڣ�����������
            Command_AddReadIndex(1);
            continue;
        }

        // 3. �ٴ���֤�����������Ƿ��㹻 58 �ֽڣ���ֹ���ҵ���ͷ������β��û��ȫ��
        if (Command_GetLength() < N10_PACKET_LEN)
        {
            return 0;
        }

        // 4. У��ͼ��� (N10 ��У�����ǰ 57 ���ֽ���ӣ����ڵ� 58 ���ֽ�)
        uint8_t sum = 0;
        for (uint8_t i = 0; i < N10_PACKET_LEN - 1; i++) {
            sum += Command_Read(read_pos + i);
        }
        if (sum != Command_Read(read_pos + N10_PACKET_LEN - 1))
        {
            // У��ʧ�ܣ����� 1 ���ֽڣ���������һ����ͷ
            Command_AddReadIndex(1);
            continue;
        }

        // 5. ͨ�����м�飡˵���ҵ���һ�������� 58 �ֽ����ݡ�
        // ���������������ⲿ�� `command` ����
        for (uint8_t i = 0; i < N10_PACKET_LEN; i++) {
            command[i] = Command_Read(read_pos + i);
        }

        // 6. ���ݿ�����ɺ󣬽��������Ķ�ָ��������� 58 ���ֽ�
        Command_AddReadIndex(N10_PACKET_LEN);
        return N10_PACKET_LEN;
    }
}
