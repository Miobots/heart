#!/usr/bin/env bash
# Builds the false-wake measurement set: about 3.3 hours of speech and music with no "Hey Mio" in
# it, as 16 kHz mono WAV, one file per kind of audio, for `mio_voice eval --background`
# (VOICE_EVAL section 4, HEART_DECISIONS 27). Like fetch_deps.sh, this touches the network; the
# binary does not.
#
#   ./fetch_background.sh
#   for f in ~/.cache/mio_voice/background/*.wav; do mio_voice eval --background "$f"; done
#
# Everything lands in $MIO_VOICE_HOME/background (about 367 MB), never in the repo. Needs curl,
# ffmpeg, tar and sha1sum/sha256sum. Every download is checked against background.sums before it
# is used, and the seven WAVs against the ones the numbers were measured on. Every source is public
# domain or CC, downloadable without a login:
#
#   en_news    VOA Global English, 2020-06-07 12:00 EDT, first 40 min      public domain (US federal
#              archive.org/details/VOA_Global_English_20200607_160000      work, 17 USC 105), except
#              what VOA airs from wire services (AP, Reuters, AFP), which stays theirs; used here
#              only to measure, never redistributed
#   en_drama   Pride and Prejudice, LibriVox dramatic reading (cast), 35 min   public domain
#              archive.org/details/prideandprejudice_1107_librivox
#   en_book    The Adventures of Sherlock Holmes, LibriVox, 20 min            public domain
#              archive.org/details/adventures_sherlockholmes_1007_librivox
#   ur_poetry  Selected Ghazals of Ghalib, LibriVox, 35 min                   public domain
#              archive.org/details/ghazals_ghalib_0809_librivox
#   ur_read    FLEURS ur_pk test split, many read speakers, 25 min            CC BY 4.0 (Google)
#              huggingface.co/datasets/google/fleurs
#   hi_book    Do Sakhiyan (Premchand), LibriVox, 30 min                      public domain
#              archive.org/details/dosakhiyan_2512_librivox
#   music      Musopen Chopin: Ballades 1 and 2, piano, 15 min                CC0
#              archive.org/details/musopen-chopin
#
# Not in it, for want of a freely licensed source: Urdu/Hindi television and film, songs with
# vocals, household noise (kitchen, fan, vacuum).
set -euo pipefail

OUT="${MIO_VOICE_HOME:-$HOME/.cache/mio_voice}/background"
SRC="$OUT/src"
SUMS="$(cd "$(dirname "$0")" && pwd)/background.sums"
mkdir -p "$SRC"

# verify <dir> <in|out> — checks every file of that kind in background.sums; 1 at the first that differs.
verify() {
  local kind algo hash name
  while read -r kind algo hash name; do
    [ "$kind" = "$2" ] || continue
    echo "$hash  $1/$name" | "${algo}sum" --quiet -c - || { echo "$name: not the file measured" >&2; return 1; }
  done < "$SUMS"
}

IA=https://archive.org/download
VOA=$IA/VOA_Global_English_20200607_160000/VOA_Global_English_20200607_160000.mp3
PAP=$IA/prideandprejudice_1107_librivox/prideandprejudice_%s_austen_64kb.mp3
HOLMES=$IA/adventures_sherlockholmes_1007_librivox/adventuresherlockholmes_01_doyle_64kb.mp3
GHALIB=$IA/ghazals_ghalib_0809_librivox
FLEURS=https://huggingface.co/datasets/google/fleurs/resolve/main/data/ur_pk/audio/test.tar.gz
PREMCHAND=$IA/dosakhiyan_2512_librivox/dosakhiyan_%s_premchand_64kb.mp3
CHOPIN=$IA/musopen-chopin/Ballade%%20no.%%20%s.mp3

ghalib=$(awk '$1 == "in" && $4 ~ /_ghalib_64kb\.mp3$/ { print $4 }' "$SUMS")  # the 35 files measured
urls=("$VOA" "$HOLMES" "$FLEURS"
      $(printf "$PAP " 01 02 03 04 05 06) $(printf "$PREMCHAND " 01 02 03 04 05 06 07)
      $(printf "$GHALIB/%s " $ghalib) $(printf "$CHOPIN " "1%20-%20Op.%2023" "2%20-%20Op.%2038"))

# Archive.org is slow per connection (about 60 kB/s here), so everything comes down at once.
# A file already complete is skipped; a partial one is resumed.
echo "fetching ${#urls[@]} files" >&2
(cd "$SRC" && curl -fsSL --retry 3 -Z --parallel-max 12 -C - --remote-name-all "${urls[@]}")
verify "$SRC" in

# path <url> — where that URL was saved.
path() { echo "$SRC/${1##*/}"; }

# clip <name> <minutes> <file>... — concatenate, cut to length, resample to 16 kHz mono 16-bit.
clip() {
  local name=$1 minutes=$2 list="$SRC/$1.txt"
  shift 2
  printf "file '%s'\n" "${@//\'/\'\\\'\'}" > "$list"  # ffmpeg concat quoting: ' becomes '\''
  ffmpeg -nostdin -loglevel error -y -f concat -safe 0 -i "$list" -t $((minutes * 60)) \
    -ac 1 -ar 16000 -c:a pcm_s16le "$OUT/$name.wav"
  echo "$name.wav: $minutes min"
}

clip en_news 40 "$(path "$VOA")"

files=(); for i in 01 02 03 04 05 06; do files+=("$(path "$(printf "$PAP" $i)")"); done
clip en_drama 35 "${files[@]}"

clip en_book 20 "$(path "$HOLMES")"

files=(); for f in $ghalib; do files+=("$SRC/$f"); done
clip ur_poetry 35 "${files[@]}"

mkdir -p "$SRC/fleurs_ur" && tar -xzf "$(path "$FLEURS")" -C "$SRC/fleurs_ur"
mapfile -t files < <(find "$SRC/fleurs_ur" -name '*.wav' | sort)
clip ur_read 25 "${files[@]}"

files=(); for i in 01 02 03 04 05 06 07; do files+=("$(path "$(printf "$PREMCHAND" $i)")"); done
clip hi_book 30 "${files[@]}"

clip music 15 "$(path "$(printf "$CHOPIN" "1%20-%20Op.%2023")")" "$(path "$(printf "$CHOPIN" "2%20-%20Op.%2038")")"

rm -rf "$SRC"
verify "$OUT" out || echo "warning: these WAVs differ from VOICE_EVAL's (another ffmpeg?); its numbers are not theirs" >&2
du -sh "$OUT"
