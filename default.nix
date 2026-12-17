{ pkgs ? import <nixpkgs> {} }:
let
  runtime = import ./shell.nix { inherit pkgs; };
  desktop = pkgs.makeDesktopItem {
    name = "driving-lab";
    desktopName = "Driving Lab";
    exec = "driving-lab";
    icon = "driving-lab";
    terminal = false;
    categories = [ "Game" "Simulation" ];
  };
in pkgs.stdenvNoCC.mkDerivation {
  pname = "driving-lab";
  version = pkgs.lib.removeSuffix "\n" (builtins.readFile ./VERSION);
  src = pkgs.lib.fileset.toSource {
    root = ./.;
    fileset = pkgs.lib.fileset.unions [
      (pkgs.lib.fileset.fileFilter (f: f.hasExt "py" || f.hasExt "lua") ./src/driving_lab)
      ./src/driving_lab/assets/driving-lab.png
      ./examples/line_follower.py
      ./examples/stdio_driver.py
    ];
  };
  dontBuild = true;
  nativeBuildInputs = [ pkgs.makeWrapper pkgs.imagemagick ];
  installPhase = ''
    runHook preInstall
    mkdir -p "$out/lib/driving-lab" "$out/bin" "$out/share/driving-lab" "$out/share/applications"
    cp -r src/driving_lab "$out/lib/driving-lab/"
    backend="$out/lib/driving-lab/driving_lab/tracks"
    cp "${runtime.DRIVING_LAB_ROAD}" "$backend/libdl_road.so"
    cp "${runtime.DRIVING_LAB_DRAW}" "$out/lib/driving-lab/driving_lab/graphics/libdl_draw.so"
    cp "${runtime.DRIVING_LAB_VULKAN}" "$out/lib/driving-lab/driving_lab/graphics/libdl_vulkan.so"
    echo 'SOURCE_SHA256 = "${builtins.hashFile "sha256" ./native/road_query.c}"' > "$backend/_road_build.py"
    cp -r examples "$out/share/driving-lab/"
    cp ${desktop}/share/applications/driving-lab.desktop "$out/share/applications/"
    for size in 16 24 32 48 64 128 256 512; do
      dest="$out/share/icons/hicolor/''${size}x$size/apps"
      mkdir -p "$dest"
      magick src/driving_lab/assets/driving-lab.png -resize "''${size}x$size" "$dest/driving-lab.png"
    done
    makeWrapper "${runtime.DRIVING_LAB_PYTHON}" "$out/bin/driving-lab" \
      --add-flags "-P -m driving_lab" \
      --prefix PYTHONPATH : "$out/lib/driving-lab" \
      --set DRIVING_LAB_SDL2 "${runtime.DRIVING_LAB_SDL2}" \
      --set DRIVING_LAB_GL "${runtime.DRIVING_LAB_GL}" \
      --prefix PATH : "${pkgs.lib.makeBinPath [ pkgs.xdg-utils pkgs.fontconfig pkgs.vgmstream pkgs.ffmpeg-headless ]}" \
      --prefix LD_LIBRARY_PATH : "${runtime.LD_LIBRARY_PATH}"
    runHook postInstall
  '';
  meta.mainProgram = "driving-lab";
}
