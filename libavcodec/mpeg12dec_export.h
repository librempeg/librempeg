#ifndef AVCODEC_MPEG12DEC_EXPORT_H
#define AVCODEC_MPEG12DEC_EXPORT_H

#include "mpegvideo.h"
#include "mpeg12dec.h"
typedef struct Mpeg12SliceContext Mpeg12SliceContext;
#include "mpeg12dec_struct.h"
/*
typedef struct IPUInstructionQueueContext IPUInstructionQueueContext;
typedef struct IPUFrameExecutionContext IPUFrameExecutionContext;
typedef struct IPUControlRegister IPUControlRegister;
typedef struct IPUMacroBlockInstructionContext IPUMacroBlockInstructionContext;
typedef struct IPUFrameExecutionContext IPUFrameExecutionContext;
typedef struct IPUControlExecutionContext IPUControlExecutionContext;
*/
#include "ipu_instructions.h"
typedef enum IPUVariantEnum IPUVariantEnum;
typedef struct IPUContext IPUContext;
#include "mpeg12dec_ipu_struct.h"

#endif /* AVCODEC_MPEG12DEC_EXPORT_H */
