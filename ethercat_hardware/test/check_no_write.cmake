# Checks that the program BIN does not call functions that write to a board or send process data.
# Usage: cmake -DNM=<nm> -DBIN=<program> -P check_no_write.cmake
execute_process(COMMAND ${NM} -uC ${BIN} OUTPUT_VARIABLE symbols RESULT_VARIABLE result)
if(NOT result EQUAL 0)
  message(FATAL_ERROR "${NM} failed on ${BIN}")
endif()
# Makes sure the check sees the calls into the driver library at all.
if(NOT symbols MATCHES "WGEeprom::readEepromPage")
  message(FATAL_ERROR "readEepromPage is not among the symbols of ${BIN}, so this check does not work")
endif()
foreach(forbidden "writeEepromPage" "writeMailbox" "WG0X::program" "writeAppRam" "txandrx_PD"
    "EtherCAT_PD_Buffer" "EthercatHardware::")
  if(symbols MATCHES "${forbidden}")
    message(FATAL_ERROR "${BIN} uses ${forbidden}")
  endif()
endforeach()
