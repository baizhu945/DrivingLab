{ pkgs ? import <nixpkgs> {} }:
let
  runtime = import ./shell.nix { inherit pkgs; };
  desktop = pkgs.makeDesktopItem {
    name = "driving-lab";
    desktopName = "Driving Lab";
    exec = "driving-lab";
    icon = "applications-games";
    categories = [ "Game" "Simulation" ];
  };
  modules = [
    "main.py" "vehicle.py" "tyre_model.py" "ac_parameters.py" "road_surface.py" "driveline.py"
    "track.py" "track_collision.py" "vehicle_collision.py" "kn5.py" "csp_config.py" "controls.py"
    "native_ui.py" "native_view.py" "native_controls.py" "ac_bindings.py"
    "content_library.py" "launcher.py" "launcher_preview.py" "bindings_ui.py"
    "app_library.py" "app_runtime.py" "app_host.lua" "app_overlay.py" "session_apps.py"
    "instrument_panel.py" "driver_rig.py" "scene_lighting.py" "session_conditions.py" "session_pages.py" "lap_timing.py" "track_rules.py" "track_host.lua"
    "garage_setup.py" "car_script.py" "car_script.lua"
    "driving_audio.py" "bank_audio.py" "car_mixer.py" "car_media.py" "media_host.lua"
  ];
  examples = [ "examples/line_follower.py" "examples/stdio_driver.py" ];
in pkgs.stdenvNoCC.mkDerivation {
  pname = "driving-lab";
  version = "0.1";
  src = pkgs.lib.fileset.toSource {
    root = ./.;
    fileset = pkgs.lib.fileset.unions (map (name: ./. + "/${name}") (modules ++ examples));
  };
  dontBuild = true;
  nativeBuildInputs = [ pkgs.makeWrapper ];
  installPhase = ''
    mkdir -p "$out/lib/driving-lab" "$out/bin"
    cp *.py car_script.lua app_host.lua track_host.lua media_host.lua "$out/lib/driving-lab/"
    cp -r examples "$out/lib/driving-lab/"
    mkdir -p "$out/share/applications"
    cp ${desktop}/share/applications/driving-lab.desktop "$out/share/applications/"
    makeWrapper "${runtime.DRIVING_LAB_PYTHON}" "$out/bin/driving-lab" \
      --add-flags "$out/lib/driving-lab/main.py" \
      --set DRIVING_LAB_SDL2 "${runtime.DRIVING_LAB_SDL2}" \
      --set DRIVING_LAB_GL "${runtime.DRIVING_LAB_GL}" \
      --prefix PATH : "${pkgs.lib.makeBinPath [ pkgs.xdg-utils pkgs.fontconfig pkgs.vgmstream pkgs.ffmpeg-headless ]}" \
      --prefix LD_LIBRARY_PATH : "${runtime.LD_LIBRARY_PATH}"
  '';
  meta.mainProgram = "driving-lab";
}
