#ifndef __DEBUG_H
#define __DEBUG_H

// 終極零共用版：U0T (GPIO1) 已獨立給按鈕 2，關閉 Serial Debug 避免搶佔腳位
#define USE_DEBUG 0
#if USE_DEBUG
  #include <Arduino.h>
  #define Debug(__info) Serial.print(__info)
#else
  #define Debug(__info)
#endif

#endif
