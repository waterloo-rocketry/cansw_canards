import difflib
import re
import sys
from pathlib import Path

# Must match MAX_LOG_ERROR_ARGS in log.h
MAX_LOG_ERROR_ARGS = 15

# Conversion letter of each printf placeholder (flags/width/precision/length modifier skipped)
PLACEHOLDER = re.compile(r'%[-+ #0]*\d*(?:\.\d*)?(?:hh|h|ll|l|L|z|j|t)?([a-zA-Z])')

def validate_error_message(path, line_number, message):
    # "%%" is a literal percent and uses no arg slot, so remove it before matching
    placeholders = PLACEHOLDER.findall(message.replace("%%", ""))

    # Each arg is stored in a 4-byte slot, so only number and char placeholders can be decoded
    for conv in placeholders:
        if (conv not in "diuoxXcfFeEgG"):
            raise ValueError(
                f"Unsupported placeholder at {path}:{line_number}: '%{conv}' in {message}. "
                f"LOG_ERROR args are 4-byte numbers, so strings (%s) and pointers (%p) can't "
                f"be logged; use one of %d %i %u %o %x %X %c %f %e %g."
            )

    if (len(placeholders) > MAX_LOG_ERROR_ARGS):
        raise ValueError(
            f"Too many placeholders at {path}:{line_number}: found {len(placeholders)} in "
            f"{message}, but LOG_ERROR accepts at most {MAX_LOG_ERROR_ARGS} args."
        )

    return True

def validate_structure(path, identifer, line_number, line):

    # Checking for a valid start
    if (not line.startswith(identifer)):
        raise ValueError(
            f"Invalid definition at {path}:{line_number}: expected the entry to start "
            f"with '{identifer}(' (the expected macro name), but found {line!r}."
        )

    # Checking for valid end
    if (line[-1] != ")"):
        raise ValueError(
            f"Invalid definition at {path}:{line_number}: entry {line!r} must end "
            f"with a closing parenthesis ')'."
        )

    return True

def validate_enum_fields(path, line_number, enum_name, enum_names_dict, enum_value, enum_values_dict):
    valid_values = "0123456789abcdef"

    # Checking if the value is a valid hexadecimal value
    if (not enum_value.startswith("0x")):
        raise ValueError(
            f"Invalid enum value at {path}:{line_number}: {enum_value!r} must start "
            f"with the hexadecimal prefix '0x'."
        )

    # Checking if the enum value contains only valid values for hexadecimal.
    for value in enum_value.removeprefix("0x"):
        if value not in valid_values:
            raise ValueError(
                f"Invalid enum value at {path}:{line_number}: {enum_value!r} contains "
                f"invalid hexadecimal character {value!r}; valid digits are 0-9 and a-f."
            )

    # Duplication enum_name check
    if (enum_name in enum_names_dict):
        raise ValueError(
            f"Duplicate enum name at {path}:{line_number}: {enum_name!r} was already "
            f"defined at line {enum_names_dict[enum_name]}."
        )

    # Duplication enum_value check (compare numerically so 0x0100 and 0x100 collide)
    if (int(enum_value, 16) in enum_values_dict):
        raise ValueError(
            f"Duplicate enum value at {path}:{line_number}: {enum_value!r} was already "
            f"assigned at line {enum_values_dict[int(enum_value, 16)]}."
        )

    return True

def parse_definitions(path, identifer, expected_num_fields):
    all_def_lines = path.read_text(encoding="utf-8").splitlines()

    enum_entries = []
    enum_names_dict = {}
    enum_values_dict = {}

    for line_number, line in enumerate(all_def_lines, start=1):
        if (line == "" or line.startswith("//") or line.startswith("/*") or line.startswith("*")):
            continue

        # Validating the overall structure of the current line
        validate_structure(path, identifer, line_number, line)

        # Splitting line into its fields
        line_fields = (line.removeprefix(identifer + "(").removesuffix(")")).split(",", expected_num_fields - 1)
        for field_num in range(len(line_fields)):
            line_fields[field_num] = line_fields[field_num].strip()

        if (len(line_fields) != expected_num_fields):
            raise ValueError(
                f"Invalid field count at {path}:{line_number}: expected at least "
                f"{expected_num_fields} fields, but found {len(line_fields)} in {line!r}."
            )

        enum_name = line_fields[0]
        enum_value = line_fields[1].lower()

        validate_enum_fields(path, line_number, enum_name, enum_names_dict, enum_value, enum_values_dict)

        # ERROR entries also have a message to check
        if (identifer == "ERROR"):
            validate_error_message(path, line_number, line_fields[3])

        # Adding enums to their respective dictionaries for duplication checking
        enum_names_dict[enum_name] = line_number
        enum_values_dict[int(enum_value, 16)] = line_number
        enum_entries.append((enum_name, enum_value))

    return enum_entries

def write_definitions(definitions_path, events_list, files_list, tasks_list):
    lines = [
        "#ifndef LOG__DEFINITIONS_H",
        "#define LOG__DEFINITIONS_H",
        "",
        "/* BEGIN GENERATED ERROR ENUM",
        "    A standard error value is split in two parts:",
        "    First two digits represent the file name",
        "    Next two digits count up from 0x00",
        "*/",
        "typedef enum __attribute__((packed)) {",
        "\tLOG_ERROR_ERROR = 0x00,"
    ]

    for enum_name, enum_value in events_list:
        lines.append(f"\tLOG_ERROR_{enum_name} = {enum_value},")

    lines.extend([
        "\tLOG_ERROR_MAX_SIZE = 0xffff",
        "} log_error_id_t;",
        "",
        'STATIC_ASSERT(sizeof(log_error_id_t) == 2, "log_error_id_t must be 2 bytes");',
        "/* END GENERATED ERROR ENUM */",
        "",
        "/* BEGIN GENERATED FILE ENUM */",
        "typedef enum __attribute__((packed)) {",
        "\tLOG_FILES_ERROR = 0x00,"
    ])

    for enum_name, enum_value in files_list:
        lines.append(f"\t{enum_name} = {enum_value},")

    lines.extend([
        "\tLOG_FILES_SIZE_PIN = 0xff",
        "} log_file_id_t;",
        "",
        'STATIC_ASSERT(sizeof(log_file_id_t) == 1, "log_file_id_t must be 1 byte");',
        "/* END GENERATED FILE ENUM */",
        "",
        "/* BEGIN GENERATED TASK ENUM",
        "    Tasks increment by one starting from 0",
        "*/",
        "typedef enum __attribute__((packed)) {",
        "\tLOG_TASK_ERROR = 0x00,"
    ])

    for enum_name, enum_value in tasks_list:
        lines.append(f"\t{enum_name} = {enum_value},")

    lines.extend([
        "\tLOG_TASK_MAX_SIZE = 0xff",
        "} log_task_id_t;",
        "",
        'STATIC_ASSERT(sizeof(log_task_id_t) == 1, "log_task_id_t must be 1 byte");',
        "/* END GENERATED TASK ENUM */",
        "",
        "#endif"
    ])

    new_text = "\n".join(lines) + "\n"

    # Only write when the contents change, since rewriting the header makes everything that
    # includes log.h recompile on every build. read_text() turns CRLF into "\n" so line endings
    # alone don't count as a change
    old_text = definitions_path.read_text(encoding="utf-8") if definitions_path.exists() else ""
    if (new_text == old_text):
        return

    diff = difflib.unified_diff(old_text.splitlines(), new_text.splitlines(),
                                "log_definitions.h (old)", "log_definitions.h (new)", lineterm="")

    # newline="\n" so the file gets the same line endings on Windows, Mac and Linux
    with open(definitions_path, "w", encoding="utf-8", newline="\n") as f:
        f.write(new_text)

def main(root):
    logger_path = root / "src" / "application" / "logger"
    dictionary_path = logger_path / "log_dictionary"
    definitions_path = (
        logger_path / "log_definitions.h"
    )

    # Parsing log_errors.def
    events_path = dictionary_path / "log_errors.def"
    events_list = parse_definitions(events_path, "ERROR", expected_num_fields = 4)

    # Parsing log_files.def
    files_path = dictionary_path / "log_files.def"
    files_list = parse_definitions(files_path, "FILE_ID", expected_num_fields = 3)

    # Parsing log_tasks.def
    tasks_path = dictionary_path / "log_tasks.def"
    tasks_list = parse_definitions(tasks_path, "TASK_ID", expected_num_fields = 3)

    write_definitions(definitions_path, events_list, files_list, tasks_list)


if __name__ == "__main__":
    # Run by hand: python scripts/run_get_def.py
    # Print def file problems as one clean line instead of a Python traceback
    try:
        main(Path(__file__).resolve().parents[1])
    except ValueError as e:
        print(f"error: {e}", file=sys.stderr)
        sys.exit(1)
elif "Import" in globals():
    # Run by PlatformIO before each build (extra_scripts in platformio.ini). PlatformIO runs
    # extra scripts through SCons, where __name__ isn't "__main__" and Import/Dir/Exit exist
    Import("env")
    try:
        main(Path(Dir("#").abspath))
    except ValueError as e:
        print(f"error: {e}", file=sys.stderr)
        Exit(1)