# The browser demo: silk and web.c as one WebAssembly file with no generated
# JavaScript, plus the page around it. Everything lands in <build>/web, ready
# to be served as static files.
if(NOT EMSCRIPTEN)
    message(FATAL_ERROR "SL_WEB needs Emscripten; use the web preset")
endif()

set(web_dir ${CMAKE_BINARY_DIR}/web)
add_executable(silk_web web.c)
target_link_libraries(silk_web PRIVATE silk silk_warnings)
target_link_options(silk_web PRIVATE
    --no-entry
    -sSTANDALONE_WASM
    -sALLOW_MEMORY_GROWTH
    -sMAXIMUM_MEMORY=512MB
)
set_target_properties(silk_web PROPERTIES
    OUTPUT_NAME silk
    SUFFIX .wasm
    RUNTIME_OUTPUT_DIRECTORY ${web_dir}
)

set(web_files index.html page.html ball.html silk.js silk-worker.js
    page-cloth.js silk-ball.js)
set(web_outputs)
foreach(file IN LISTS web_files)
    add_custom_command(
        OUTPUT ${web_dir}/${file}
        COMMAND ${CMAKE_COMMAND} -E copy
            ${CMAKE_CURRENT_SOURCE_DIR}/${file} ${web_dir}/${file}
        DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/${file}
    )
    list(APPEND web_outputs ${web_dir}/${file})
endforeach()
add_custom_target(silk_web_page ALL DEPENDS ${web_outputs})
