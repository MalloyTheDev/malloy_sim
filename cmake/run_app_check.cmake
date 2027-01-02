# Run the terminal app once on each scenario and check BOTH how it exited and what
# it printed (issue #65). CTest's PASS_REGULAR_EXPRESSION on its own ignores the
# exit code, so an app that printed a refusal yet returned success, the failure
# issue #31 guards against, would still pass.
#
#   cmake -DAPP=<exe> -DSCENARIO=<file>[;<file>...] -DEXPECT_EXIT=<code>
#         -DEXPECT_OUTPUT=<regex> [-DEXPECT_STDERR=<regex>]
#         -P cmake/run_app_check.cmake
#
# EXPECT_OUTPUT is matched against stdout and stderr together, and EXPECT_STDERR,
# when given, against stderr alone: a warning there must not reach the results on
# stdout (issue #90). Every scenario must meet all of it. The check fails, with
# the app's whole output shown, on any other exit code, on a crash (which reports
# no exit code at all, so it can never equal the expected one), or when nothing
# matches.
cmake_minimum_required(VERSION 3.21)

foreach(required IN ITEMS APP SCENARIO EXPECT_EXIT EXPECT_OUTPUT)
    if(NOT DEFINED ${required})
        message(FATAL_ERROR "run_app_check: ${required} is not set")
    endif()
endforeach()

foreach(scenario IN LISTS SCENARIO)
    execute_process(
        COMMAND "${APP}" "${scenario}"
        RESULT_VARIABLE exit_code
        OUTPUT_VARIABLE results
        ERROR_VARIABLE errors)
    set(output "${results}${errors}")

    set(problem "")
    if(NOT "${exit_code}" STREQUAL "${EXPECT_EXIT}")
        set(problem "exited with '${exit_code}', expected ${EXPECT_EXIT}")
    elseif(NOT "${output}" MATCHES "${EXPECT_OUTPUT}")
        set(problem "printed nothing matching '${EXPECT_OUTPUT}'")
    elseif(DEFINED EXPECT_STDERR AND NOT "${errors}" MATCHES "${EXPECT_STDERR}")
        set(problem "printed nothing on stderr matching '${EXPECT_STDERR}'")
    endif()

    if(problem)
        message("${output}")
        message(FATAL_ERROR "run_app_check: ${scenario}: the app ${problem}")
    endif()
endforeach()
