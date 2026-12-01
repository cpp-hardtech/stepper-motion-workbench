cmake_minimum_required(VERSION 3.20)

file(MAKE_DIRECTORY "${RECIPE_DIR}")

function(check_recipe_output name contents expected_status expected_stdout expected_stderr)
    cmake_parse_arguments(RECIPE "" "HEADER_PREFIX" "" ${ARGN})
    set(recipe "${RECIPE_DIR}/${name}.csv")
    file(WRITE "${recipe}" "${RECIPE_HEADER_PREFIX}x_delta,y_delta,ticks\n${contents}")
    execute_process(
        COMMAND "${RECIPE_PROGRAM}" ${RECIPE_UNPARSED_ARGUMENTS} "${recipe}"
        RESULT_VARIABLE status
        OUTPUT_VARIABLE output
        ERROR_VARIABLE error
    )
    if(NOT status STREQUAL expected_status OR NOT output STREQUAL expected_stdout OR
       NOT error STREQUAL expected_stderr)
        message(FATAL_ERROR "${name}: unexpected status ${status}: ${output}${error}")
    endif()
endfunction()

function(check_recipe name contents expected_status expected_output)
    if(expected_status STREQUAL "0")
        check_recipe_output("${name}" "${contents}" 0 "${expected_output}\n" "" ${ARGN})
    else()
        check_recipe_output("${name}" "${contents}" "${expected_status}" "" "${expected_output}\n" ${ARGN})
    endif()
endfunction()

check_recipe(split "8,3,32000" 0 "segments=1 ticks=32000 x=8 y=3")
check_recipe(explicit_plus_x "+8,-4,32000\n" 0 "segments=1 ticks=32000 x=8 y=-4")
check_recipe(explicit_plus_y "-8,+4,32000\n" 0 "segments=1 ticks=32000 x=-8 y=4")
check_recipe(explicit_plus_out_of_range "+129,0,32000\n" 1
    "line 2: step delta or tick count out of range")
set(index 0)
foreach(delta IN ITEMS "+-8" "++8" "+" "+ 8")
    check_recipe("invalid_plus_${index}" "${delta},0,32000\n" 1
        "line 2: expected x_delta,y_delta,ticks integers")
    math(EXPR index "${index} + 1")
endforeach()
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

set(trace_header "line,axis,start_tick,end_tick,delta,end_position\n")
set(trace_rows [=[2,X,0,32000,8,8
2,Y,0,21334,2,2
2,Y,21334,32000,1,3
3,X,32000,35200,0,8
3,Y,32000,35200,0,3
4,X,35200,67200,-8,0
4,Y,35200,67200,-4,-1
]=])
check_recipe_output(trace "8,3,32000\n0,0,3200\n-8,-4,32000\n" 0
    "${trace_header}${trace_rows}" "" --trace-csv)

check_recipe_output(trace_inexact "0,0,3200\n10,0,20001\n" 1
    "${trace_header}2,X,0,3200,0,0\n2,Y,0,3200,0,0\n"
    "line 3: exact timing not achievable\n" --trace-csv)
