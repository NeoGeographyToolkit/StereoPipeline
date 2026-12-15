# Write asp_date_config.h with the current commit and the UTC build date. Runs
# at configure time and in script mode on every build (target asp_date_config).
# The file is rewritten only when its content changes.
# Inputs: ASP_SOURCE_DIR, ASP_DATE_CONFIG_FILE.

execute_process(COMMAND git log -1 --format=%h
                WORKING_DIRECTORY ${ASP_SOURCE_DIR}
                OUTPUT_VARIABLE ASP_COMMIT_ID
                OUTPUT_STRIP_TRAILING_WHITESPACE
                ERROR_QUIET)

# The date in UTC agrees with the nightly build, which starts late at night in
# PST and is published the next day.
string(TIMESTAMP ASP_BUILD_DATE "%Y-%m-%d" UTC)

configure_file(${ASP_SOURCE_DIR}/src/asp/asp_date_config.h.in
               ${ASP_DATE_CONFIG_FILE})
