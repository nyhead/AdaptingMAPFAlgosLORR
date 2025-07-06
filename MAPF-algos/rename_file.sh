#!/bin/bash
# This script renames all .h and .cpp files by adding a prefix (e.g., "lns2_")
# and automatically updates all #include references in source files.

prefix="lns2_"

# Find all .h and .cpp files that do NOT already have the prefix.
find . -type f \( -name "*.h"  -o -name ".hpp" -o -name "*.cpp" \) ! -name "${prefix}*" | while IFS= read -r file; do
    dir=$(dirname "$file")
    base=$(basename "$file")

    # Construct the new file name
    newfile="${dir}/${prefix}${base}"

    echo "Renaming '$file' to '$newfile'"
    mv "$file" "$newfile"

    # Extract the original filename without the directory
    oldname="$base"
    newname="${prefix}${base}"

    # Update all #include references in project files
    find . -type f \( -name "*.cpp" -o -name ".hpp" -o -name "*.h" \) -exec sed -i "s|#include \"$oldname\"|#include \"$newname\"|g" {} +

done

echo "Renaming and include update completed."