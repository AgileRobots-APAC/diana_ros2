#!/usr/bin/env python3
"""Filter compile_commands.json to only include diana_* packages."""

import json
import os
import sys
import tempfile


def filter_compile_commands(input_file, output_file, pattern='diana_'):
    """
    Filter compile_commands.json to only include packages matching pattern.

    Reduces clang-tidy analysis scope by filtering the compilation database
    to only include entries for Diana packages, excluding third-party
    libraries (gtest, ROS2, etc). This significantly accelerates clang-tidy
    execution.

    Parameters
    ----------
    input_file : str
        Path to compile_commands.json to filter
    output_file : str
        Path to write filtered database
    pattern : str, optional
        Package name pattern to include (default: 'diana_')

    """
    with open(input_file, 'r') as f:
        commands = json.load(f)

    # Filter entries to only include diana_* packages
    filtered = []
    for entry in commands:
        file_path = entry.get('file', '')
        # Only include files that contain pattern in path (our code)
        if f'/src/{pattern}' in file_path or f'/{pattern}' in file_path:
            filtered.append(entry)

    # Write the replacement atomically. Never overwrite a recovery backup.
    backup_file = input_file.replace('.json', '_original.json')
    if output_file == input_file:
        try:
            os.link(input_file, backup_file)
        except FileExistsError:
            raise RuntimeError(
                f'Existing recovery backup {backup_file}; inspect it before restoring or removing it.')

    directory = os.path.dirname(os.path.abspath(output_file))
    temp_path = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', dir=directory, delete=False) as f:
            temp_path = f.name
            os.chmod(temp_path, os.stat(input_file).st_mode & 0o777)
            json.dump(filtered, f, indent=2)
        os.replace(temp_path, output_file)
    finally:
        if temp_path is not None and os.path.exists(temp_path):
            os.unlink(temp_path)

    print(f'Filtered {len(commands)} entries to {len(filtered)} entries')
    if output_file != input_file:
        print(f'Written to {output_file}')


def restore_compile_commands(build_dir):
    """
    Restore compile_commands.json from backup if it exists.

    Used for cleanup after testing or to revert to full analysis scope.
    Restores the original unfiltered compilation database for cases where
    full clang-tidy analysis is needed.

    Parameters
    ----------
    build_dir : str
        Build directory containing compile_commands.json

    """
    input_file = os.path.join(build_dir, 'compile_commands.json')
    backup_file = input_file.replace('.json', '_original.json')

    if os.path.exists(backup_file):
        os.replace(backup_file, input_file)
        print(f'Restored {input_file} from backup')


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print('Usage: .filter_compile_commands.py <build_dir> [--restore]')
        sys.exit(1)

    build_dir = sys.argv[1]
    restore_mode = '--restore' in sys.argv
    input_file = os.path.join(build_dir, 'compile_commands.json')

    if restore_mode:
        restore_compile_commands(build_dir)
        sys.exit(0)

    if not os.path.exists(input_file):
        print(f'Error: {input_file} not found')
        sys.exit(1)

    # Replace compile_commands.json in place
    filter_compile_commands(input_file, input_file)
