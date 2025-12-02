idf_component_register(SRCS 
                    "voip_app.c"
                    "audio_io.cpp"
                    "sip_basic.c"
                    "MicDevice/mic_device.cpp"
                    "MicDevice/mic_processor.cpp"
                    "MicDevice/mic_i2s_driver.cpp"
                    "device/device.cpp"
                    
                    INCLUDE_DIRS "." "MicDevice" "device")