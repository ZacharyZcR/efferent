#!/bin/sh
# Download the models used by the `speech` feature from the official
# sherpa-onnx GitHub releases and check each file's sha256.
# Usage: scripts/fetch-speech-models.sh [dir]   (default: $EFFERENT_MODELS or ~/.cache/efferent/models)
set -eu

dest=${1:-${EFFERENT_MODELS:-$HOME/.cache/efferent/models}}
base=https://github.com/k2-fsa/sherpa-onnx/releases/download

sha256() {
	if command -v sha256sum >/dev/null; then sha256sum "$1"; else shasum -a 256 "$1"; fi | cut -d' ' -f1
}

# fetch <release path> <sha256>: download into $dest (unless present), verify, unpack tarballs.
fetch() {
	file=$(basename "$1")
	dir=${file%.tar.bz2}
	if [ "$dir" != "$file" ] && [ -d "$dir" ]; then
		echo "have $dir"
		return
	fi
	if [ ! -e "$file" ]; then
		curl -fL --retry 3 -o "$file.part" "$base/$1"
		mv "$file.part" "$file"
	fi
	got=$(sha256 "$file")
	if [ "$got" != "$2" ]; then
		echo "sha256 mismatch for $file: got $got" >&2
		rm -f "$file"
		exit 1
	fi
	if [ "$dir" != "$file" ]; then
		tar xjf "$file"
		rm "$file"
	fi
	echo "ok   $file"
}

mkdir -p "$dest"
cd "$dest"
# Voice activity: Silero VAD v5 (MIT).
fetch asr-models/silero_vad_v5.onnx 6b99cbfd39246b6706f98ec13c7c50c6b299181f2474fa05cbc8046acc274396
# Recognition: Paraformer-large zh, int8 (FunASR / ModelScope; see README for the licence).
fetch asr-models/sherpa-onnx-paraformer-zh-2023-09-14.tar.bz2 9c49fd9c6fb63de8e18c1054cf3d100f804741b7e608e187923cd8ff09fa9f03
# Speech output: MeloTTS zh_en (MIT).
fetch tts-models/vits-melo-tts-zh_en.tar.bz2 e58351ed7149f290a54534538badd4077cdbe6fddc964b24d0bee870415d1514
echo "models in $dest"
