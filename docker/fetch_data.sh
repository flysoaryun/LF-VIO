#!/bin/bash
# Download PALVIO sequence ID06 (1.9 GB, ~35 s, Google Drive folder from the README) into $1.
set -e
DIR=${1:-./palvio}; mkdir -p "$DIR"
ID=1SRDr9dmiOj7e2UNWXv0sa6oAiyPQ0kOh
[ -f "$DIR/ID06.bag" ] && { echo "$DIR/ID06.bag exists"; exit 0; }
curl -L -o "$DIR/ID06.bag" "https://drive.usercontent.google.com/download?id=${ID}&export=download&confirm=t"
echo "9db51d8e09800db3a9a31a53054d05c0  $DIR/ID06.bag" | md5sum -c -
