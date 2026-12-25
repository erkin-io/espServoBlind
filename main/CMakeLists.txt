idf_component_register(SRCS "esp_zb_customized_server.c" "health.c"
                       INCLUDE_DIRS ".")

# For tests only: "idf.py -DSERVO_TEST_HOOKS=1 build" adds a USB command that fakes a lost
# connection, a frozen Zigbee task or a crash (see health.c). Not in a normal build.
if(SERVO_TEST_HOOKS)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE SERVO_TEST_HOOKS)
endif()
