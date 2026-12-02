#ifndef DMA_H
#define DMA_H

#include "CoreImp.h"
#define DMA_INT_COMPLETE (DMA_IT_TC | DMA_IT_TE | DMA_IT_DME)
#define DMA_INT_HALFCOMPLETE (DMA_IT_TC | DMA_IT_TE | DMA_IT_DME | DMA_IT_HT)
HAL_StatusTypeDef DMA_Start_IT(DMA_HandleTypeDef *hdma, uint32_t SrcAddress, uint32_t DstAddress, uint32_t DataLength, 
                                    uint32_t Mode, uint32_t Direction, uint32_t MemInc, uint32_t interrupts = DMA_INT_COMPLETE) noexcept;
#endif
