#include "libavutil/avutil.h"
#include "libavutil/log.h"
#include "libavutil/mem.h"
#include "mpeg12dec_export.h"
#include "mpeg12vlc.h"
#include "mpegutils.h"
#include "mpegvideodata.h"
#include "mpegvideodec.h"
#include <string.h>

#if 0
size_t ff_ipu_calc_priv_data_skip_to_ipu_iec_ctx(AVCodecContext *avctx)
{
    size_t ret = 0;
    int ofst_sz_fld_sz = sizeof(size_t);

    if (avctx->priv_data) {
        if (*(size_t*)((char*)avctx->priv_data + (ofst_sz_fld_sz*1)))
            ret = *(size_t*)((char*)avctx->priv_data + (ofst_sz_fld_sz*1));
    }

    return ret;
}

void ff_ipu_init_inst_exec_list(AVCodecContext *avctx, int x, int y)
{
    size_t skip = ff_ipu_calc_priv_data_skip_to_ipu_iec_ctx(avctx);
    if (skip) {
        IPUInstructionExecutionContext *ie = (IPUInstructionExecutionContext*)((char*)avctx->priv_data + skip);

        if ((!(x % 16)) && (!(y % 16))) {
            ie->inst = ((x+15)/16) * ((y+15)/16);

            size_t inst_d_size;
            if (!av_size_mult(ie->inst, sizeof(IPUBlockInstructionContext), &inst_d_size)) {
                if (!ie->inst_d)
                    ie->inst_d = av_mallocz(inst_d_size);

                if (ie->inst_d) {
                    int x_clc = 0, y_clc = 0;
                    IPUBlockInstructionContext *inst_d = NULL;

                    for (int i = 0; i < ie->inst; i++) {
                        inst_d = ie->inst_d + i;
                        inst_d->starting_x = x_clc;
                        inst_d->starting_y = y_clc;

                        x_clc += 16;
                        inst_d->ending_x = x_clc;
                        if (x_clc == x) {
                            y_clc += 16;
                            inst_d->ending_y = y_clc;
                            x_clc ^= x_clc;
                        }
                    }
                }
            }
        }
    }
}

void ff_ipu_ctrl_byte_signal(AVCodecContext *avctx, int ipu_flags_exist)
{
    size_t skip = ff_ipu_calc_priv_data_skip_to_ipu_iec_ctx(avctx);
    if (skip) {
        IPUInstructionExecutionContext *ie = (IPUInstructionExecutionContext*)((char*)avctx->priv_data + skip);

        if (ipu_flags_exist < 0)
            ie->ipu_flags_exist = 0;
        else if (ipu_flags_exist > 1)
            ie->ipu_flags_exist = 1;
        else
            ie->ipu_flags_exist = ipu_flags_exist;
    }
}

void ff_ipu_iq_comms_signal(AVCodecContext *avctx, int iq_comms)
{
    size_t skip = ff_ipu_calc_priv_data_skip_to_ipu_iec_ctx(avctx);
    if (skip) {
        IPUInstructionExecutionContext *ie = (IPUInstructionExecutionContext*)((char*)avctx->priv_data + skip);

        if (iq_comms < 0)
            ie->iq_comms = 0;
        else if (iq_comms > 1)
            ie->iq_comms = 1;
        else
            ie->iq_comms = iq_comms;
    }
}

void ff_ipu_set_ctrl(AVCodecContext *avctx, IPUControlRegister ctrl)
{
    size_t skip = ff_ipu_calc_priv_data_skip_to_ipu_iec_ctx(avctx);
    if (skip) {
        IPUInstructionExecutionContext *ie = (IPUInstructionExecutionContext*)((char*)avctx->priv_data + skip);
        IPUControlRegister *ctrl_in = &ie->ctrl;

        /*
         * coded_block_pattern can range from 0 to 63,
         * naturally as it's a 6-bit register var from IPU_CTRL.
         */
        if (ctrl.coded_block_pattern < 0)
            ctrl_in->coded_block_pattern = 0;
        else if (ctrl.coded_block_pattern > 63)
            ctrl_in->coded_block_pattern = 63;
        else
            ctrl_in->coded_block_pattern = ctrl.coded_block_pattern;

        /*
         * allowed values of intra_dc_precision are as follows:
         * 0 (8-bit), 1 (9-bit), 2 (10-bit), 3 (reserved)
         */
        if (ctrl.intra_dc_precision < 0)
            ctrl_in->intra_dc_precision = 0;
        else if (ctrl.intra_dc_precision > 3)
            ctrl_in->intra_dc_precision = 3;
        else
            ctrl_in->intra_dc_precision = ctrl.intra_dc_precision;

        /* alternate_scan is either 0 (zigzag scanning) or 1 (alternate scanning) */
        if (ctrl.alternate_scan < 0)
            ctrl_in->alternate_scan = 0;
        else if (ctrl.alternate_scan > 1)
            ctrl_in->alternate_scan = 1;
        else
            ctrl_in->alternate_scan = ctrl.alternate_scan;

        /* intra_vlc_format is either:
         * - 0 (MPEG1-compatible 2-dimensional VLC table)
         * - 1 (2-dimensional VLC table specially for intra macro block)
         */
        if (ctrl.intra_vlc_format < 0)
            ctrl_in->intra_vlc_format = 0;
        else if (ctrl.intra_vlc_format > 1)
            ctrl_in->intra_vlc_format = 1;
        else
            ctrl_in->intra_vlc_format = ctrl.intra_vlc_format;

        /* q_scale_step is either 0 (linear step) or 1 (non-linear step) */
        if (ctrl.q_scale_step < 0)
            ctrl_in->q_scale_step = 0;
        else if (ctrl.q_scale_step > 1)
            ctrl_in->q_scale_step = 1;
        else
            ctrl_in->q_scale_step = ctrl.q_scale_step;

        /* mpeg1_bitstream is either 0 (MPEG-2 bit stream) or 1 (MPEG-1 bit stream) */
        if (ctrl.mpeg1_bitstream < 0)
            ctrl_in->mpeg1_bitstream = 0;
        else if (ctrl.mpeg1_bitstream > 1)
            ctrl_in->mpeg1_bitstream = 1;
        else
            ctrl_in->mpeg1_bitstream = ctrl.mpeg1_bitstream;

        /*
         * allowed values of picture_type are as follows:
         * 0 (reserved), 1 (I-picture), 2 (P-picture), 3 (B-picture), 4 (D-picture)
         */
        if (ctrl.picture_type < 0)
            ctrl_in->picture_type = 0;
        else if (ctrl.picture_type > 4)
            ctrl_in->picture_type = 4;
        else
            ctrl_in->picture_type = ctrl.picture_type;

        // whether or not the entire IPU decoding process should be reset.
        if (ctrl.reset < 0)
            ctrl_in->reset = 0;
        else if (ctrl.reset > 1)
            ctrl_in->reset = 1;
        ctrl_in->reset = ctrl.reset;
    }
}

void ff_ipu_set_inst_to_exec_from_start(AVCodecContext *avctx, IPUBlockCommand cmd, IPUIBDECArguments args, int x, int y, int max_x, int max_y)
{
    size_t skip = ff_ipu_calc_priv_data_skip_to_ipu_iec_ctx(avctx);
    if (skip) {
        IPUInstructionExecutionContext *ie = (IPUInstructionExecutionContext*)((char*)avctx->priv_data + skip);
        IPUBlockInstructionContext *bic = NULL;
        IPUIBDECArguments *args_in = NULL;
        int is_expected_targeted_res = (!(x % 16)) && (!(y % 16));
        int is_expected_max_res = (!(max_x % 16)) && (!(max_y % 16));

        if (is_expected_targeted_res && is_expected_max_res) {
            int expected_inst_c = ((max_x+15)/16) * ((max_y+15)/16);
            if (ie->inst == expected_inst_c) {
                int bic_goto = ((x+15)/16);
                if (bic_goto == 0)
                    bic_goto = ((y+15)/16) * ((max_x+15)/16) + ((x+15)/16);

                for (int i = bic_goto; i < ie->inst; i++) {
                    bic = ie->inst_d + i;
                    bic->cmd = cmd;

                    args_in = &bic->args;
                    if ((cmd == IPU_CMD_IDEC) | (cmd == IPU_CMD_BDEC)) {
                        args_in->quant_step_code = args.quant_step_code;
                        if (cmd == IPU_CMD_IDEC)
                            args_in->dtd = args.dtd;
                        else if (cmd == IPU_CMD_BDEC) {
                            args_in->dct_type = args.dct_type;
                            args_in->reset_dc_pred = args.reset_dc_pred;
                            args_in->is_intra_mb = args.is_intra_mb;
                        }
                    }
                }
            }
        }
    }
}

void ff_ipu_close_block_inst_comm(AVCodecContext *avctx)
{
    size_t skip = ff_ipu_calc_priv_data_skip_to_ipu_iec_ctx(avctx);
    if (skip) {
        IPUInstructionExecutionContext *ie = (IPUInstructionExecutionContext*)((char*)avctx->priv_data + skip);

        if (ie->inst_d)
            av_freep(&ie->inst_d);
    }
}

void ff_ipu_queue_ctrl_exec(AVPacket *avpkt, IPUControlRegister ctrl, int is_busy)
{
    IPUInstructionQueueContext *iq = (IPUInstructionQueueContext*)avpkt->side_data->data;
    IPUControlRegister *ctrl_in = &iq->next_ctrl;

    iq->iq_type = IPU_IQ_CTRL;

    if (is_busy < 0)
        iq->busy_until_next_ctrl_execution = 0;
    else if (is_busy > 1)
        iq->busy_until_next_ctrl_execution = 1;
    else
        iq->busy_until_next_ctrl_execution = is_busy;

    /*
     * coded_block_pattern can range from 0 to 63,
     * naturally as it's a 6-bit register var from IPU_CTRL.
     */
    if (ctrl.coded_block_pattern < 0)
        ctrl_in->coded_block_pattern = 0;
    else if (ctrl.coded_block_pattern > 63)
        ctrl_in->coded_block_pattern = 63;
    else
        ctrl_in->coded_block_pattern = ctrl.coded_block_pattern;

    /*
     * allowed values of intra_dc_precision are as follows:
     * 0 (8-bit), 1 (9-bit), 2 (10-bit), 3 (reserved)
     */
    if (ctrl.intra_dc_precision < 0)
        ctrl_in->intra_dc_precision = 0;
    else if (ctrl.intra_dc_precision > 3)
        ctrl_in->intra_dc_precision = 3;
    else
        ctrl_in->intra_dc_precision = ctrl.intra_dc_precision;

    /* alternate_scan is either 0 (zigzag scanning) or 1 (alternate scanning) */
    if (ctrl.alternate_scan < 0)
        ctrl_in->alternate_scan = 0;
    else if (ctrl.alternate_scan > 1)
        ctrl_in->alternate_scan = 1;
    else
        ctrl_in->alternate_scan = ctrl.alternate_scan;

    /* intra_vlc_format is either:
     * - 0 (MPEG1-compatible 2-dimensional VLC table)
     * - 1 (2-dimensional VLC table specially for intra macro block)
     */
    if (ctrl.intra_vlc_format < 0)
        ctrl_in->intra_vlc_format = 0;
    else if (ctrl.intra_vlc_format > 1)
        ctrl_in->intra_vlc_format = 1;
    else
        ctrl_in->intra_vlc_format = ctrl.intra_vlc_format;

    /* q_scale_step is either 0 (linear step) or 1 (non-linear step) */
    if (ctrl.q_scale_step < 0)
        ctrl_in->q_scale_step = 0;
    else if (ctrl.q_scale_step > 1)
        ctrl_in->q_scale_step = 1;
    else
        ctrl_in->q_scale_step = ctrl.q_scale_step;

    /* mpeg1_bitstream is either 0 (MPEG-2 bit stream) or 1 (MPEG-1 bit stream) */
    if (ctrl.mpeg1_bitstream < 0)
        ctrl_in->mpeg1_bitstream = 0;
    else if (ctrl.mpeg1_bitstream > 1)
        ctrl_in->mpeg1_bitstream = 1;
    else
        ctrl_in->mpeg1_bitstream = ctrl.mpeg1_bitstream;

    /*
     * allowed values of picture_type are as follows:
     * 0 (reserved), 1 (I-picture), 2 (P-picture), 3 (B-picture), 4 (D-picture)
     */
    if (ctrl.picture_type < 0)
        ctrl_in->picture_type = 0;
    else if (ctrl.picture_type > 4)
        ctrl_in->picture_type = 4;
    else
        ctrl_in->picture_type = ctrl.picture_type;

    // whether or not the entire IPU decoding process should be reset.
    if (ctrl.reset < 0)
        ctrl_in->reset = 0;
    else if (ctrl.reset > 1)
        ctrl_in->reset = 1;
    ctrl_in->reset = ctrl.reset;
}

void ff_ipu_queue_inst_exec_from_start(AVPacket *avpkt, IPUBlockCommand next_cmd, IPUIBDECArguments next_args, int x, int y, int max_x, int max_y, int is_busy)
{
    IPUInstructionQueueContext *iq = (IPUInstructionQueueContext*)avpkt->side_data->data;
    IPUIBDECArguments *args_in = &iq->next_args;

    iq->iq_type = IPU_IQ_CMD;

    if (is_busy < 0)
        iq->busy_until_next_cmd_instruction = 0;
    else if (is_busy > 1)
        iq->busy_until_next_cmd_instruction = 1;
    else
        iq->busy_until_next_cmd_instruction = is_busy;

    iq->next_cmd = next_cmd;

    if ((next_cmd >= IPU_CMD_IDEC) && (next_cmd <= IPU_CMD_VDEC)) {
        if (next_args.quant_step_code < 0)
            args_in->quant_step_code = 0;
        else if (next_args.quant_step_code > 31)
            args_in->quant_step_code = 31;
        else
            args_in->quant_step_code = next_args.quant_step_code;

        if (next_cmd == IPU_CMD_IDEC) {
            if (next_args.dtd < 0)
                args_in->dtd = 0;
            else if (next_args.dtd > 1)
                args_in->dtd = 1;
            else
                args_in->dtd = next_args.dtd;
        } else if (next_cmd == IPU_CMD_BDEC) {
            if (next_args.dct_type < 0)
                args_in->dct_type = 0;
            else if (next_args.dct_type > 1)
                args_in->dct_type = 1;
            else
                args_in->dct_type = next_args.dct_type;
            //
            if (next_args.reset_dc_pred < 0)
                args_in->reset_dc_pred = 0;
            else if (next_args.reset_dc_pred > 1)
                args_in->reset_dc_pred = 1;
            else
                args_in->reset_dc_pred = next_args.reset_dc_pred;
            //
            if (next_args.is_intra_mb < 0)
                args_in->is_intra_mb = 0;
            else if (next_args.is_intra_mb > 1)
                args_in->is_intra_mb = 1;
            else
                args_in->is_intra_mb = next_args.is_intra_mb;
        }
    }

    int is_expected_targeted_res = (!(x % 16)) && (!(y % 16));
    int is_expected_max_res = (!(max_x % 16)) && (!(max_y % 16));

    if (is_expected_targeted_res && is_expected_max_res) {
        int expected_inst_c = ((max_x+15)/16) * ((max_y+15)/16);
        int bic_goto = ((x+15)/16);
        if (bic_goto == 0)
            bic_goto = ((y+15)/16) * ((max_x+15)/16) + ((x+15)/16);

        if ((bic_goto >= 0) && (bic_goto <= expected_inst_c)) {
            iq->blk_i = bic_goto;
            iq->blk_i_end = -1;
        }
    }
}

void ff_ipu_execute_queued_ctrl(IPUInstructionQueueType iq_type, IPUInstructionQueueContext *iq, IPUInstructionExecutionContext *ie)
{
    if (iq && ie) {
        if ((iq_type == IPU_IQ_CTRL) && (iq->busy_until_next_ctrl_execution) && (!(ie->executing))) {
            ie->ctrl.coded_block_pattern = iq->next_ctrl.coded_block_pattern;
            ie->ctrl.intra_dc_precision = iq->next_ctrl.intra_dc_precision;
            ie->ctrl.alternate_scan = iq->next_ctrl.alternate_scan;
            ie->ctrl.intra_vlc_format = iq->next_ctrl.intra_vlc_format;
            ie->ctrl.q_scale_step = iq->next_ctrl.q_scale_step;
            ie->ctrl.mpeg1_bitstream = iq->next_ctrl.mpeg1_bitstream;
            ie->ctrl.picture_type = iq->next_ctrl.picture_type;
            ie->ctrl.reset = ie->ctrl.reset;

            iq->busy_until_next_ctrl_execution = 0;
        }
    }
}

void ff_ipu_execute_queued_cmd(IPUInstructionQueueType iq_type, IPUInstructionQueueContext *iq, IPUInstructionExecutionContext *ie)
{
    if (iq && ie) {
        if ((iq_type == IPU_IQ_CMD) && (iq->busy_until_next_cmd_instruction) && (!(ie->executing))) {
            if (iq->blk_i_end == -1) {
                for (int i = iq->blk_i; i < ie->inst; i++) {
                    IPUBlockInstructionContext *inst_d = ie->inst_d + i;

                    inst_d->cmd = iq->next_cmd;
                    if ((iq->next_cmd >= IPU_CMD_IDEC) && (iq->next_cmd <= IPU_CMD_BDEC)) {
                        IPUIBDECArguments *args_d = &inst_d->args;

                        args_d->quant_step_code = iq->next_args.quant_step_code;
                        if (iq->next_cmd == IPU_CMD_IDEC)
                            args_d->dtd = iq->next_args.dtd;
                        else if (iq->next_cmd == IPU_CMD_BDEC) {
                            args_d->dct_type = iq->next_args.dct_type;
                            args_d->reset_dc_pred = iq->next_args.reset_dc_pred;
                            args_d->is_intra_mb = iq->next_args.is_intra_mb;
                        }
                    }
                }
            }

            iq->busy_until_next_cmd_instruction = 0;
        }
    }
}

void ff_ipu_ctrl_byte_signal(AVCodecContext *avctx, int ipu_flags_exist)
{
    size_t skip = ff_ipu_calc_priv_data_skip_to_ipu_iec_ctx(avctx);
    if (skip) {
        IPUInstructionExecutionContext *ie = (IPUInstructionExecutionContext*)((char*)avctx->priv_data + skip);

        if (ipu_flags_exist < 0)
            ie->ipu_flags_exist = 0;
        else if (ipu_flags_exist > 1)
            ie->ipu_flags_exist = 1;
        else
            ie->ipu_flags_exist = ipu_flags_exist;
    }
}

int ff_ipu_new_inst_queue(IPUInstructionQueueContext *queue_store)
{
    return 0;
}

void ff_ipu_close_ipu_context(AVCodecContext *avctx)
{
    // (todo)
}

void ff_ipu_struct_register_class_info(AVPacket *avpkt, const char *class_name)
{
    if (class_name) {
        int name_pos = 0;
        int name_size = 0;
        char name_char = 0;
        while (1) {
            name_char = class_name[name_pos];
            if (name_char)
                name_size++;
            else
                break;
            name_pos++;
        }

        if (name_size > 0) {
            if (avpkt->side_data) {
                int existing_classes[2] = {0, 0};
                for (int i = (avpkt->side_data_elems - 1); i < avpkt->side_data_elems; i++) {
                    if (avpkt->side_data[0].type == AV_PKT_DATA_NEW_EXTRADATA) {
                        IPUClassDescriptor *class_str = (IPUClassDescriptor*)avpkt->side_data[i].data;
                        if (class_str->name) {
                            if (!memcmp(class_str->name, "IPUInstructionQueueContext", name_size)) {
                                existing_classes[0]++;
                                if (existing_classes[0])
                                    break;
                            }
                        } else {
                            if (!memcmp(class_name, "IPUInstructionQueueContext", name_size)) {
                                if (!class_str->class_size)
                                    class_str->class_size = sizeof(IPUInstructionQueueContext);
                            }
                            if (!class_str->class_ptr || (class_str->class_ptr != (void*)class_str))
                                class_str->class_ptr = (void*)class_str;
                            if (!class_str->name_size)
                                class_str->name_size = name_size;
                            if (!class_str->name) {
                                class_str->name = (char*)av_mallocz(name_size+1);
                                if (class_str->name)
                                    memcpy(class_str->name, class_name, name_size);
                            }
                        }
                    }
                }
            }
        }
    }
}

void ff_ipu_clear_existing_class_info(AVPacket *avpkt)
{
    if (avpkt->side_data) {
        for (int i = (avpkt->side_data_elems - 1); i < avpkt->side_data_elems; i++) {
            if (avpkt->side_data[0].type == AV_PKT_DATA_NEW_EXTRADATA) {
                IPUClassDescriptor *class_str = (IPUClassDescriptor*)avpkt->side_data[i].data;
                if (class_str->name) {
                    av_freep(&class_str->name);
                    class_str->name_size = 0;
                    if (class_str->class_size) {
                        memset(class_str+sizeof(IPUClassDescriptor), 0, class_str->class_size);
                        class_str->class_size = 0;
                    }
                    if (class_str->class_ptr)
                        class_str->class_ptr = NULL;
                    /* whatever is allocated in the above pointer will be deallocated elsewhere. */
                }
            }
        }
    }
}

static int ff_ipu_class_lookup(AVPacket *avpkt, const char *class_name, void **result)
{
    int found = 0;

    if (avpkt->side_data) {
        for (int i = (avpkt->side_data_elems - 1); i < avpkt->side_data_elems; i++) {
            if (avpkt->side_data[0].type == AV_PKT_DATA_NEW_EXTRADATA) {
                IPUClassDescriptor *class_str = (IPUClassDescriptor*)avpkt->side_data[i].data;
                if (class_str->class_ptr == class_str) {
                    if (!memcmp(class_name, "IPUInstructionQueueContext", class_str->name_size)) {
                        if (result)
                            *(result) = class_str;
                        found = 1;
                        break;
                    }
                }
            }
        }
    }

    if (found)
        return 0;
    return 1;
}

void ff_ipu_queue_ctrl_exec(AVPacket *avpkt, IPUControlRegister ctrl, int is_busy)
{
    IPUInstructionQueueContext *iq = NULL;

    if (!ff_ipu_class_lookup(avpkt, "IPUInstructionQueueContext", (void**)&iq)) {
        IPUInstructionQueueExecutionContext *queue = &iq->queue;

        if (!iq->execute_on_the_fly) {
            if (iq->in_execution) {
                if (iq->type == IPU_IQ_CTRL) {
                    IPUInstructionQueueCTRLExecutionContext *ctrl_queue = &queue->ctrl;
                    if (ctrl_queue->busy_until_next_ctrl_execution)
                        av_log(avpkt, AV_LOG_INFO, "queued IPU_CTRL instruction cannot be executed because the previous one is already in progress.\n");
                }
            } else {
                iq->type = IPU_IQ_CTRL;

                IPUInstructionQueueCTRLExecutionContext *ctrl_queue = &queue->ctrl;
                ctrl_queue->busy_until_next_ctrl_execution = (is_busy < 0) ? 0 : (is_busy > 1) ? 1 : is_busy;

                IPUControlRegister *ctrl_in = &ctrl_queue->next_ctrl;

                /* coded_block_pattern can range from 0-63 (max 6-bit value possible). */
                ctrl_in->coded_block_pattern = (ctrl.coded_block_pattern < 0) ? 0 :
                                               (ctrl.coded_block_pattern > 63) ? 63 :
                                                ctrl.coded_block_pattern;

                /* allowed values of intra_dc_precision are as follows:
                 * 0 (8-bit), 1 (9-bit), 2 (10-bit), 3 (reserved) */
                ctrl_in->intra_dc_precision = (ctrl.intra_dc_precision < 0) ? 0 :
                                              (ctrl.intra_dc_precision > 3) ? 3 :
                                               ctrl.intra_dc_precision;

                /* alternate_scan is either 0 (zigzag scanning) or 1 (alternate scanning) */
                ctrl_in->alternate_scan = (ctrl.alternate_scan < 0) ? 0 :
                                          (ctrl.alternate_scan > 1) ? 1 :
                                           ctrl.alternate_scan;

                /* allowed values of intra_vlc_format are as follows:
                 * - 0 (MPEG1-compatible 2-dimensional VLC table)
                 * - 1 (2-dimensional VLC table specially for intra macro block) */
                ctrl_in->intra_vlc_format = (ctrl.intra_vlc_format < 0) ? 0 :
                                            (ctrl.intra_vlc_format > 1) ? 1 :
                                             ctrl.intra_vlc_format;

                /* q_scale_step is either 0 (linear step) or 1 (non-linear step) */
                ctrl_in->q_scale_step = (ctrl.q_scale_step < 0) ? 0 :
                                        (ctrl.q_scale_step > 1) ? 1 :
                                         ctrl.q_scale_step;

                /* mpeg1_bitstream is either 0 (MPEG-2 bit stream) or 1 (MPEG-1 bit stream) */
                ctrl_in->mpeg1_bitstream = (ctrl.mpeg1_bitstream < 0) ? 0 :
                                           (ctrl.mpeg1_bitstream > 1) ? 1 :
                                            ctrl.mpeg1_bitstream;

                /* allowed values of picture_type are as follows:
                 * 0 (reserved), 1 (I-picture), 2 (P-picture), 3 (B-picture), 4 (D-picture) */
                ctrl_in->picture_type = (ctrl.picture_type < 0) ? 0 :
                                        (ctrl.picture_type > 4) ? 4 :
                                         ctrl.picture_type;

                /* signals a reset of the entire IPU decoding process */
                ctrl_in->reset = (ctrl.reset < 0) ? 0 :
                                 (ctrl.reset > 1) ? 1 :
                                  ctrl.reset;

                iq->in_execution++;
            }
        }
    }
}

void ff_ipu_queue_ctrl_exec2(AVPacket *avpkt, const uint32_t ctrl, int is_busy)
{
    IPUInstructionQueueContext *iq = NULL;

    if (!ff_ipu_class_lookup(avpkt, "IPUInstructionQueueContext", (void**)&iq)) {
        IPUInstructionQueueExecutionContext *queue = &iq->queue;

        if (!iq->execute_on_the_fly) {
            if (iq->in_execution) {
                if (iq->type == IPU_IQ_CTRL) {
                    IPUInstructionQueueCTRLExecutionContext *ctrl_queue = &queue->ctrl;
                    if (ctrl_queue->busy_until_next_ctrl_execution)
                        av_log(avpkt, AV_LOG_INFO, "queued IPU_CTRL instruction cannot be executed because the previous one is already in progress.\n");
                }
            } else {
                iq->type = IPU_IQ_CTRL;

                IPUInstructionQueueCTRLExecutionContext *ctrl_queue = &queue->ctrl;
                ctrl_queue->busy_until_next_ctrl_execution = (is_busy < 0) ? 0 : (is_busy > 1) ? 1 : is_busy;

                IPUControlRegister *ctrl_in = &ctrl_queue->next_ctrl;

                /* coded_block_pattern can range from 0-63 (max 6-bit value possible). */
                ctrl_in->coded_block_pattern = (ctrl >> 8) & 0x3f;

                /* allowed values of intra_dc_precision are as follows:
                 * 0 (8-bit), 1 (9-bit), 2 (10-bit), 3 (reserved) */
                ctrl_in->intra_dc_precision = (ctrl >> 16) & 3;

                /* alternate_scan is either 0 (zigzag scanning) or 1 (alternate scanning) */
                ctrl_in->alternate_scan = (ctrl >> 20) & 1;

                /* allowed values of intra_vlc_format are as follows:
                 * - 0 (MPEG1-compatible 2-dimensional VLC table)
                 * - 1 (2-dimensional VLC table specially for intra macro block) */
                ctrl_in->intra_vlc_format = (ctrl >> 21) & 1;

                /* q_scale_step is either 0 (linear step) or 1 (non-linear step) */
                ctrl_in->q_scale_step = (ctrl >> 22) & 1;

                /* mpeg1_bitstream is either 0 (MPEG-2 bit stream) or 1 (MPEG-1 bit stream) */
                ctrl_in->mpeg1_bitstream = (ctrl >> 23) & 1;

                /* allowed values of picture_type are as follows:
                 * 0 (reserved), 1 (I-picture), 2 (P-picture), 3 (B-picture), 4 (D-picture) */
                ctrl_in->picture_type = (ctrl >> 24) & 7;

                /* signals a reset of the entire IPU decoding process */
                ctrl_in->reset = (ctrl >> 30) & 1;

                iq->in_execution++;
            }
        }
    }
}
#endif

void ff_ipu_upload_decoding_info_from_dat_sz_packet(AVPacket *avpkt, IPUSquareSoftDATSZDecodingInfo *info)
{
    if (avpkt->side_data && (avpkt->side_data_elems == 1)) {
        if ((avpkt->side_data[0].type == AV_PKT_DATA_NEW_EXTRADATA) && (avpkt->side_data[0].size == sizeof(IPUSquareSoftDATSZDecodingInfo))) {
            IPUSquareSoftDATSZDecodingInfo *data = (IPUSquareSoftDATSZDecodingInfo*)avpkt->side_data[0].data;
            data->macroblocks = info->macroblocks;
            data->is_p_picture = info->is_p_picture;
            data->ipic_q_scale_code = info->ipic_q_scale_code;
            data->ppic_q_scale_code = info->ppic_q_scale_code;
            data->ivf_ascn_cfg = info->ivf_ascn_cfg;
            data->idcp_cfg = info->idcp_cfg;
            data->mp1_qscst_cfg = info->mp1_qscst_cfg;
        }
    }
}

void ff_ipu_ctrl_exec(IPUContext *ipu, const uint32_t ipu_ctrl)
{
    if (ipu) {
        MPVContext *const m = &ipu->m.c;
        int picture_type = (ipu_ctrl >> 24) & 7;
        int reset = (ipu_ctrl >> 30) & 1;

        if (reset)
            ipu_reset(ipu);

        ipu->cbp = (ipu_ctrl >> 8) & 0x3f;
        m->intra_dc_precision = (ipu_ctrl >> 16) & 3;
        m->alternate_scan = (ipu_ctrl >> 20) & 1;
        m->intra_vlc_format = (ipu_ctrl >> 21) & 1;
        m->q_scale_type = (ipu_ctrl >> 22) & 1;
        ipu->mpeg1 = (ipu_ctrl >> 23) & 1;

        switch (picture_type) {
            case 0: /* reserved, though in practice, may default to... */
            case 1: /* I-picture */
                m->pict_type = AV_PICTURE_TYPE_I;
                break;
            case 2: /* P-picture */
                m->pict_type = AV_PICTURE_TYPE_P;
                break;
            case 3: /* B-picture */
                m->pict_type = AV_PICTURE_TYPE_B;
                break;
            case 4:
                /* AVPictureType doesn't have D-picture type implemented,
                    * meaning we'll have to signal it ourselves without it.
                    */
                m->pict_type = AV_PICTURE_TYPE_NONE;
                ipu->d_picture = 1;
                break;
            default:
                /* just default to this one for now. */
                m->pict_type = AV_PICTURE_TYPE_I;
                break;
        }

        ff_permute_scantable(m->intra_scantable.permutated,
                                m->alternate_scan ? ff_alternate_vertical_scan : ff_zigzag_direct,
                                m->idsp.idct_permutation);
    }
}

int ff_ipu_cmd_exec(IPUContext *ipu, AVFrame *frame, const uint32_t ipu_cmd, const int mb_id, const int x, const int y)
{
    if (ipu) {
        int command_option = (ipu_cmd >> 28) & 0xf;
        MPVContext *const m = &ipu->m.c;
        GetBitContext *const gb = &ipu->m.gb;
        int16_t (*const block)[64] = ipu->m.block;
        int ret;
        int mb_type;
        uint8_t *y1 = NULL, *y2 = NULL, *y3 = NULL, *y4 = NULL, *cb = NULL, *cr = NULL;
        switch (command_option) {
            case 1:
                if (mb_id == 0)
                    ipu->m.last_dc[0] = ipu->m.last_dc[1] = ipu->m.last_dc[2] = 128 << m->intra_dc_precision;

                m->frame_pred_frame_dct = !((ipu_cmd >> 24) & 1);

                if ((ret = ipu_get_macroblock_type(ipu, x, y)) == AVERROR_INVALIDDATA)
                    return ret;
                mb_type = ret;

                m->qscale = IS_QUANT(mb_type)
                          ? mpeg_get_qscale(gb, m->q_scale_type)
                          : (ipu_cmd >> 16) & 0x1f;

                //s->cbp = 0x3f;

                memset(block, 0, 6 * sizeof(*block));

                for (int n = 0; n < 6; n++) {
                    switch (n) {
                        case 0:
                            y1 = frame->data[0] + y * frame->linesize[0] + x;
                            break;
                        case 1:
                            y2 = frame->data[0] + y * frame->linesize[0] + x + 8;
                            break;
                        case 2:
                            y3 = frame->data[0] + (y + 8) * frame->linesize[0] + x;
                            break;
                        case 3:
                            y4 = frame->data[0] + (y + 8) * frame->linesize[0] + x + 8;
                            break;
                        case 4:
                            cb = frame->data[1] + (y >> 1) * frame->linesize[1] + (x >> 1);
                            break;
                        case 5:
                            cr = frame->data[2] + (y >> 1) * frame->linesize[2] + (x >> 1);
                            break;
                        default:
                            break;
                    }

                    ret = (ipu->mpeg1)
                        ? ff_mpeg1_decode_block_intra(gb, m->intra_matrix,
                                                      m->intra_scantable.permutated,
                                                      ipu->m.last_dc, block[n],
                                                      n, m->qscale)
                        : mpeg2_decode_block_intra(&ipu->m, block[n], n);

                    if (ret < 0)
                        return ret;
                }

                m->idsp.idct_put(y1, frame->linesize[0], block[0]);
                m->idsp.idct_put(y2, frame->linesize[0], block[1]);
                m->idsp.idct_put(y3, frame->linesize[0], block[2]);
                m->idsp.idct_put(y4, frame->linesize[0], block[3]);
                m->idsp.idct_put(cb, frame->linesize[1], block[4]);
                m->idsp.idct_put(cr, frame->linesize[2], block[5]);

                if (ipu->mb_count == 0) {
                    int mb_code = get_vlc2(gb, ff_mbincr_vlc, MBINCR_VLC_BITS, 2);
                    if (mb_code < 0) {
                        av_log(m->avctx, AV_LOG_ERROR, "mb incr damaged\n");
                        return AVERROR_INVALIDDATA;
                    }
                    if (mb_code > 33) {
                        if (mb_code == 35) {
                            if (show_bits(gb, 15) != 0)
                                av_log(m->avctx, AV_LOG_ERROR, "end mismatch\n");
                            ipu->mb_count = 33;
                        }
                    } else {
                        ipu->mb_count += mb_code;
                    }
                }

                if (ipu->mb_count > 0) {
                    ipu->m.last_dc[0] = ipu->m.last_dc[1] = ipu->m.last_dc[2] = 128 << m->intra_dc_precision;
                    ipu->mb_count = 0;
                }

                break;
            default:
                break;
        }
    }

    return 0;
}
