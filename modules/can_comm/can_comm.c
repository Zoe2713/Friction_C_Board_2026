#include "can_comm.h"
#include "memory.h"
#include "stdlib.h"
#include "crc8.h"
#include "bsp_dwt.h"
#include "bsp_log.h"

static void CANCommResetRx(CANCommInstance *ins)
{
    memset(ins->raw_recvbuf, 0, ins->cur_recv_len);
    ins->recv_state = 0;
    ins->cur_recv_len = 0;
}

static uint8_t CANCommIsHeaderFrame(CANCommInstance *comm, CANInstance *can_ins)
{
    return (can_ins->rx_len >= 2u &&
            can_ins->rx_buff[0] == CAN_COMM_HEADER &&
            can_ins->rx_buff[1] == comm->recv_data_len);
}

static void CANCommRxCallback(CANInstance *can_ins)
{
    CANCommInstance *comm = (CANCommInstance *)can_ins->id;
    const uint16_t now_ms = (uint16_t)DWT_GetTimeline_ms();
    const uint8_t is_header = CANCommIsHeaderFrame(comm, can_ins);

    if (comm->recv_state &&
        (uint16_t)(now_ms - comm->last_rx_time_ms) > CAN_COMM_RX_FRAGMENT_TIMEOUT_MS)
    {
        CANCommResetRx(comm);
    }
    comm->last_rx_time_ms = now_ms;

    if (is_header)
    {
        if (comm->recv_state && comm->cur_recv_len != 0u)
        {
            comm->resync_count++;
            CANCommResetRx(comm);
        }
        comm->recv_state = 1u;
    }
    else if (can_ins->rx_buff[0] == CAN_COMM_HEADER && comm->recv_state == 0u)
    {
        comm->invalid_len_count++;
        return;
    }

    if (!comm->recv_state)
    {
        return;
    }

    if (comm->cur_recv_len + can_ins->rx_len > comm->recv_buf_len)
    {
        comm->overflow_count++;
        CANCommResetRx(comm);
        return;
    }

    memcpy(comm->raw_recvbuf + comm->cur_recv_len, can_ins->rx_buff, can_ins->rx_len);
    comm->cur_recv_len += can_ins->rx_len;

    if (comm->cur_recv_len != comm->recv_buf_len)
    {
        return;
    }

    if (comm->raw_recvbuf[comm->recv_buf_len - 1u] != CAN_COMM_TAIL)
    {
        comm->tail_error_count++;
        CANCommResetRx(comm);
        return;
    }

    if (comm->raw_recvbuf[comm->recv_buf_len - 2u] != crc_8(comm->raw_recvbuf + 2u, comm->recv_data_len))
    {
        comm->crc_error_count++;
        CANCommResetRx(comm);
        return;
    }

    memcpy(comm->unpacked_recv_data, comm->raw_recvbuf + 2u, comm->recv_data_len);
    comm->update_flag = 1u;
    DaemonReload(comm->comm_daemon);
    CANCommResetRx(comm);
}

static void CANCommLostCallback(void *cancomm)
{
    CANCommInstance *comm = (CANCommInstance *)cancomm;
    comm->lost_count++;
    CANCommResetRx(comm);
    LOGWARNING("[can_comm] rx[0x%x] lost. lost[%u] crc[%u] tail[%u] len[%u] ovf[%u] rsync[%u] txfail[%u]",
               comm->can_ins->rx_id,
               comm->lost_count,
               comm->crc_error_count,
               comm->tail_error_count,
               comm->invalid_len_count,
               comm->overflow_count,
               comm->resync_count,
               comm->tx_fail_count);
}

CANCommInstance *CANCommInit(CANComm_Init_Config_s *comm_config)
{
    CANCommInstance *ins = (CANCommInstance *)malloc(sizeof(CANCommInstance));
    memset(ins, 0, sizeof(CANCommInstance));

    ins->recv_data_len = comm_config->recv_data_len;
    ins->recv_buf_len = comm_config->recv_data_len + CAN_COMM_OFFSET_BYTES;
    ins->send_data_len = comm_config->send_data_len;
    ins->send_buf_len = comm_config->send_data_len + CAN_COMM_OFFSET_BYTES;
    ins->raw_sendbuf[0] = CAN_COMM_HEADER;
    ins->raw_sendbuf[1] = comm_config->send_data_len;
    ins->raw_sendbuf[comm_config->send_data_len + CAN_COMM_OFFSET_BYTES - 1u] = CAN_COMM_TAIL;

    comm_config->can_config.id = ins;
    comm_config->can_config.can_module_callback = CANCommRxCallback;
    ins->can_ins = CANRegister(&comm_config->can_config);

    Daemon_Init_Config_s daemon_config = {
        .callback = CANCommLostCallback,
        .owner_id = (void *)ins,
        .reload_count = comm_config->daemon_count,
    };
    ins->comm_daemon = DaemonRegister(&daemon_config);
    return ins;
}

void CANCommSend(CANCommInstance *instance, uint8_t *data)
{
    uint8_t crc8;
    uint8_t send_len;

    memcpy(instance->raw_sendbuf + 2u, data, instance->send_data_len);
    crc8 = crc_8(data, instance->send_data_len);
    instance->raw_sendbuf[2u + instance->send_data_len] = crc8;

    for (size_t i = 0; i < instance->send_buf_len; i += 8u)
    {
        send_len = instance->send_buf_len - i >= 8u ? 8u : instance->send_buf_len - i;
        CANSetDLC(instance->can_ins, send_len);
        memcpy(instance->can_ins->tx_buff, instance->raw_sendbuf + i, send_len);
        if (!CANTransmit(instance->can_ins, CAN_COMM_TX_TIMEOUT_MS))
        {
            instance->tx_fail_count++;
            break;
        }
    }
}

void *CANCommGet(CANCommInstance *instance)
{
    instance->update_flag = 0u;
    return instance->unpacked_recv_data;
}

uint8_t CANCommIsOnline(CANCommInstance *instance)
{
    return DaemonIsOnline(instance->comm_daemon);
}