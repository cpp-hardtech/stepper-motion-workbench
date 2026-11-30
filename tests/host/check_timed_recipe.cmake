cmake_minimum_required(VERSION 3.20)

file(MAKE_DIRECTORY "${RECIPE_DIR}")

function(check_recipe name contents expected_status expected_output)
    cmake_parse_arguments(RECIPE "" "HEADER_PREFIX" "" ${ARGN})
    set(recipe "${RECIPE_DIR}/${name}.csv")
    file(WRITE "${recipe}" "${RECIPE_HEADER_PREFIX}x_delta,y_delta,ticks\n${contents}")
    execute_process(
        COMMAND "${RECIPE_PROGRAM}" "${recipe}"
        RESULT_VARIABLE status
        OUTPUT_VARIABLE output
        ERROR_VARIABLE error
    )
    if(expected_status STREQUAL "0")
        set(expected_stdout "${expected_output}\n")
        set(expected_stderr "")
    else()
        set(expected_stdout "")
        set(expected_stderr "${expected_output}\n")
    endif()
    if(NOT status STREQUAL expected_status OR NOT output STREQUAL expected_stdout OR
       NOT error STREQUAL expected_stderr)
        message(FATAL_ERROR "${name}: unexpected status ${status}: ${output}${error}")
    endif()
endfunction()

check_recipe(split "8,3,32000" 0 "segments=1 ticks=32000 x=8 y=3")
string(ASCII 239 187 191 utf8_bom)
check_recipe(bom "8,3,32000\r\n" 0 "segments=1 ticks=32000 x=8 y=3"
    HEADER_PREFIX "${utf8_bom}")
check_recipe(bom_in_row "${utf8_bom}8,3,32000\n" 1
    "line 2: expected x_delta,y_delta,ticks integers")
check_recipe(dwell "0,0,3200\n0,0,65535\n" 0 "segments=2 ticks=68735 x=0 y=0")
check_recipe(exact "10,0,20000\r\n" 0 "segments=1 ticks=20000 x=10 y=0")
check_recipe(inexact "0,0,3200\n10,0,20001\n" 1 "line 3: exact timing not achievable")
string(REPEAT "8,-4,32000\n" 10 long_recipe)
check_recipe(streamed "${long_recipe}" 0 "segments=10 ticks=320000 x=80 y=-40")
check_recipe(bad_row "8,3,32000,\n" 1 "line 2: expected x_delta,y_delta,ticks integers")
check_recipe(out_of_range "8,3,65536\n" 1 "line 2: step delta or tick count out of range")
check_recipe(empty "" 1 "No timed segments in the CSV")
