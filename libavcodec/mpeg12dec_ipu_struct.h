#ifndef AVCODEC_MPEG12DEC_IPU_STRUCT_H
#define AVCODEC_MPEG12DEC_IPU_STRUCT_H

#include "mpeg12dec_export.h"

typedef enum IPUVariantEnum {
    IPU_DEFAULT,
    IPU_SQUARESOFT,
    IPU_END
} IPUVariantEnum;

typedef struct IPUContext {
    size_t m_offset;
    size_t ipu_inst_queue_offset;
    size_t ipu_frame_exec_offset;
    size_t ipu_variant_offset;

    Mpeg12SliceContext m;
    IPUInstructionQueueContext *ipu_inst_queue;
    IPUFrameExecutionContext ipu_frame_exec;
    IPUVariantEnum ipu_variant;

    int has_own_intra_matrix;
    int intra_matrix_changed;
    int has_own_nonintra_matrix;
    int nonintra_matrix_changed;

    int flags; // for IPU bitstream only
    int mpeg1;
    int dct_type_decode;
} IPUContext;

#endif /* AVCODEC_MPEG12DEC_IPU_STRUCT_H */
