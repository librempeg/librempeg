#ifndef AVCODEC_MPEG12DEC_IPU_STRUCT_H
#define AVCODEC_MPEG12DEC_IPU_STRUCT_H

#include "mpeg12dec_export.h"
#include "ipu_instructions.h"

typedef enum IPUVariantEnum {
    IPU_DEFAULT,
    IPU_SQUARESOFT1,
    IPU_SQUARESOFT2,
    IPU_END
} IPUVariantEnum;

typedef struct IPUContext {
    Mpeg12SliceContext m;
    //IPUInstructionQueueContext *ipu_inst_queue;
    //IPUFrameExecutionContext ipu_frame_exec;
    IPUVariantEnum ipu_variant;
    //IPUControlExecutionContext *ctrl;

    int own_ipu_bytecode;
    int has_ipu_ctrl_byte;
    int has_own_intra_matrix;
    int intra_matrix_uploaded;
    int intra_matrix_changed;
    int has_own_nonintra_matrix;
    int nonintra_matrix_uploaded;
    int nonintra_matrix_changed;

    int macroblocks;

    int flags; /* present in standard IPU (ipum) files, does not necessarily have to be part of the IPU frame bitstream */
    int cbp; /* coded block pattern */
    int mpeg1;
    int d_picture;
    int dct_type_decode;
    int mb_count;

    void *our_extradata;
} IPUContext;

int ipu_get_macroblock_type(IPUContext *ipu, int x, int y);
void ipu_reset(IPUContext *s);

#endif /* AVCODEC_MPEG12DEC_IPU_STRUCT_H */
