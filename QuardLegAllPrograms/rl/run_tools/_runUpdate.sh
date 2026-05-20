#!/usr/bin/env bash
# _runUpdate.sh
set -euo pipefail
dirname="$( cd "$( dirname "$0" )" >/dev/null 2>&1 && pwd )" #获取绝对目录
# update 目录相对于脚本目录
UPDATE_DIR="${dirname}/update"

log() { echo "[runUpdate] $*"; }

# Ensure we run in script dir
cd "${dirname}"

# If update dir missing or empty, nothing to do
if [ ! -d "${UPDATE_DIR}" ]; then
	log "No update directory (${UPDATE_DIR}) found. Nothing to do."
	exit 1
fi

# include hidden files as well
shopt -s nullglob dotglob
items=("${UPDATE_DIR}"/*)
if [ ${#items[@]} -eq 0 ]; then
	log "Update directory is empty. Nothing to do."
	exit 2
fi

log "Found ${#items[@]} update items in ${UPDATE_DIR}. Processing..."

for src in "${UPDATE_DIR}"/*; do
	# skip if no match
	[ -e "$src" ] || continue
	name="$(basename "$src")"
	dest="${dirname}/${name}"

	# avoid copying '.' or '..'
	if [ "$name" = "." ] || [ "$name" = ".." ]; then
		continue
	fi

	log "Processing update item: $name"

	if [ ! -e "$dest" ]; then
		# no existing target: move entire item into place
		if mv "$src" "$dest"; then
			log "Moved new item: $name -> $dest"
		else
			log "Failed to move $name into place; keeping incoming in update dir"
			# do not remove incoming; leave it for later retry
		fi
		continue
	fi

	# dest exists. If both are directories, merge contents.
	if [ -d "$src" ] && [ -d "$dest" ]; then
		log "$name is a directory and exists. Merging contents."
		for child in "$src"/*; do
			[ -e "$child" ] || continue
			child_name="$(basename "$child")"
			child_dest="$dest/$child_name"
			if [ ! -e "$child_dest" ]; then
				if mv "$child" "$child_dest"; then
					log "Moved $child_name into $dest/"
				else
					log "Failed to move $child_name; keeping incoming in update dir"
					# leave incoming for later retry
				fi
			else
				# replacement needed
				if [ -d "$child" ] && [ -d "$child_dest" ]; then
					# both are directories -> merge contents of incoming dir into existing dir
					log "Both $child_name and destination exist as directories; merging their contents."
					for inner in "$child"/*; do
						[ -e "$inner" ] || continue
						inner_name="$(basename "$inner")"
						inner_dest="$child_dest/$inner_name"
						if [ ! -e "$inner_dest" ]; then
							if mv "$inner" "$inner_dest"; then
								log "Moved $inner_name into $child_dest/"
							else
								log "Failed to move $inner_name; keeping incoming in update dir"
							fi
						else
							# inner exists: try to replace file or merge recursively if dir
							if [ -d "$inner" ] && [ -d "$inner_dest" ]; then
								# simple recursive merge (one level)
								for ii in "$inner"/*; do
									[ -e "$ii" ] || continue
									ii_name="$(basename "$ii")"
									ii_dest="$inner_dest/$ii_name"
									if mv -f "$ii" "$ii_dest" 2>/dev/null; then
										log "Merged $ii_name into $inner_dest/"
									else
										log "Failed to merge $ii_name into $inner_dest/; keeping incoming"
									fi
								done
								rmdir "$inner" 2>/dev/null || true
							else
								if mv -f "$inner" "$inner_dest" 2>/dev/null; then
									log "Replaced existing $inner_name in $child_dest/"
								else
									log "Replace failed for $inner_name (leave existing), keeping incoming"
								fi
							fi
						fi
					done
					# try to remove now-empty incoming child dir
					rmdir "$child" 2>/dev/null || true
				else
					if mv -f "$child" "$child_dest" 2>/dev/null; then
						log "Replaced existing $child_name in $dest/"
					else
						log "Replace failed for $child_name (leave existing), keeping incoming"
						# leave incoming for later retry
					fi
				fi
			fi
		done
		# Attempt to remove the (now possibly empty) src dir; if not empty, leave it so remaining items persist
		rmdir "$src" 2>/dev/null || true
		continue
	fi

	# dest exists but not both directories (file vs file or file vs dir). Try to replace dest.
	if mv -f "$src" "$dest" 2>/dev/null; then
		log "Replaced $dest with incoming $name"
	else
		log "Failed to replace $dest with $name (likely in use). Keeping existing and leaving incoming in update dir."
		# do not remove incoming
	fi
done

log "Update processing finished."

exit 0
