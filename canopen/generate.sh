#!/usr/bin/env bash
# Generates OD.c and OD.h from io_board.eds with the official CANopen editor. Needs Docker.
# Run it after every change of the EDS file.
set -euo pipefail
cd "$(dirname "$0")"
editor=38e2016a48e40156b4fbb76483c857304f773103
docker run --rm -v "$PWD:/od" -e editor="$editor" mcr.microsoft.com/dotnet/sdk:8.0 bash -c '
  git clone -q https://github.com/CANopenNode/CANopenEditor.git /editor && cd /editor && git checkout -q "$editor"
  dotnet run --project EDSSharp -f net8.0 -p:BuildNet8=true -- \
    --infile /od/io_board.eds --outfile /tmp/OD --type CanOpenNodeV4
  cp /tmp/OD.c /tmp/OD.h /od/ && chown --reference=/od/io_board.eds /od/OD.c /od/OD.h'
