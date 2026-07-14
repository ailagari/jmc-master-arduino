/*==============================================================================
  JMCConfig.h  -  Compile-time platform selection for the JMC_MASTER library
==============================================================================
  This header is included by every library translation unit (JMCBus.cpp,
  JMCMotor.cpp) AND by the sketch, so the platform switch is consistent across
  the whole build. (An #define placed only in the .ino would NOT reach the
  library .cpp files, since each is compiled separately.)

  --------------------------------------------------------------------------
  Controllino  : leave JMC_USE_CONTROLLINO defined. Bring the bus up with
                 bus.beginControllino(baud). Uses the built-in RS-485 on
                 Serial3 - no DE pin wiring needed.

  Generic board: COMMENT OUT the line below. Wire your RS-485 transceiver's
                 DE (and RE, if separate) to a GPIO and bring the bus up with
                 bus.begin(baud, dePin[, rePin]).
  --------------------------------------------------------------------------*/
#ifndef JMCConfig_h
#define JMCConfig_h

#define JMC_USE_CONTROLLINO      // <-- comment this out for a generic Arduino

#endif
