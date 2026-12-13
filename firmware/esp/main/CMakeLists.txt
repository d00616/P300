set(srcs air.c app_main.c auth.c button.c crumb.c capture.c led.c cert.c co2log.c device_common.c ha.c json_util.c maint.c mqtt.c net.c notify.c notify_fmt.c selftest.c settings.c store.c update.c
         update_manifest.c web.c zigbee.c)
list(APPEND srcs device.c device_gateway.c device_avr.c updi_port.c tap.c)

# AVR firmware of the same release (compact image, tools/avrimg.py; built by firmware/avr first), flashed over UPDI
# whenever the AVR runs another one
set(embed web/index.html)
set(AVR_BIN ${CMAKE_CURRENT_LIST_DIR}/../../avr/build/p300-avr.img)
if(EXISTS ${AVR_BIN})
    list(APPEND embed ${AVR_BIN})
endif()
# public key for signed updates (tools/release.py genkey); without it only uploads are possible
set(UPDATE_KEY ${CMAKE_CURRENT_LIST_DIR}/update_key.pem)
if(EXISTS ${UPDATE_KEY})
    list(APPEND embed_txt ${UPDATE_KEY})
endif()

idf_component_register(SRCS ${srcs}
                       INCLUDE_DIRS .
                       EMBED_FILES ${embed}
                       EMBED_TXTFILES ${embed_txt}
                       PRIV_REQUIRES p300lib esp_wifi esp_netif esp_event nvs_flash esp_http_server esp_driver_uart esp_driver_gpio
                                     esp_timer mbedtls esp_app_format app_update json mqtt spiffs esp_http_client
                                     esp_https_server esp_netif esp-tls mdns esp-zigbee-lib esp-zboss-lib esp_coex ieee802154 esp_driver_tsens espcoredump esp_partition)
# panic record in RTC memory (crumb.c)
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=esp_panic_handler")
if(EXISTS ${AVR_BIN})
    target_compile_definitions(${COMPONENT_LIB} PRIVATE HAVE_AVR_IMAGE=1)
endif()
if(EXISTS ${UPDATE_KEY})
    target_compile_definitions(${COMPONENT_LIB} PRIVATE HAVE_UPDATE_KEY=1)
endif()
# optional functions (lib/protocol.h), off in releases: idf.py -DP300_KINDLE=1 build (AVR with make KINDLE=1)
if(P300_KINDLE)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE P300_KINDLE=1)
endif()
