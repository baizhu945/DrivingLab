{ pkgs ? import <nixpkgs> {} }:
let python = pkgs.python3.withPackages (p: [ p.numpy p.pillow p.tkinter p.lupa ]);
    native = import ./native { inherit pkgs; };
in pkgs.mkShell {
  packages = [ python pkgs.SDL2 pkgs.libGL pkgs.xdg-utils pkgs.fontconfig pkgs.vgmstream pkgs.ffmpeg-headless ];
  shellHook = ''
    if [ -d "$PWD/src/driving_lab" ]; then
      export PYTHONPATH="$PWD/src''${PYTHONPATH:+:$PYTHONPATH}"
    fi
  '';
  DRIVING_LAB_SHELL = "1";
  DRIVING_LAB_PYTHON = "${python}/bin/python3";
  DRIVING_LAB_SDL2 = "${pkgs.SDL2}/lib/libSDL2-2.0.so.0";
  DRIVING_LAB_GL = "${pkgs.libGL}/lib/libGL.so.1";
  DRIVING_LAB_ROAD = "${native}/lib/road_query.so";
  DRIVING_LAB_DRAW = "${native}/lib/track_draw.so";
  DRIVING_LAB_VULKAN = "${import ./native/vulkan { inherit pkgs; }}/lib/libdl_vulkan.so";
  LD_LIBRARY_PATH = pkgs.lib.makeLibraryPath [ pkgs.SDL2 pkgs.libGL ];
}
