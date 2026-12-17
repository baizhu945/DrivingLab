{ pkgs ? import <nixpkgs> {}, windows ? false }:
let
  mingw = pkgs.pkgsCross.mingw-msvcrt-x86_64.stdenv.cc;
  library = if windows then "dl_vulkan.dll" else "libdl_vulkan.so";
in
pkgs.stdenv.mkDerivation {
  pname = "driving-lab-vulkan";
  version = "1";
  src = ./.;
  nativeBuildInputs = [ pkgs.glslang ] ++ (if windows then [ mingw ] else [ pkgs.pkg-config ]);
  buildInputs = pkgs.lib.optionals (!windows) [ pkgs.SDL2 pkgs.vulkan-headers pkgs.vulkan-loader ];
  dontStrip = windows;
  buildPhase = ''
    glslangValidator -V scene.vert --vn sceneVertex -o scene_vertex.h
    glslangValidator -V -DSHADOW scene.vert --vn shadowVertex -o shadow_vertex.h
    glslangValidator -V scene.frag --vn sceneFragment -o scene_fragment.h
    glslangValidator -V -DCUTOUT scene.frag --vn cutoutFragment -o cutout_fragment.h
    glslangValidator -V shadow.frag --vn shadowFragment -o shadow_fragment.h
    flags=(-std=c++17 -O2 -Wall -Wextra -Wno-missing-field-initializers)
  '' + (if windows then ''
    cross=x86_64-w64-mingw32
    $cross-g++ "''${flags[@]}" -I${pkgs.vulkan-headers}/include \
      -I${pkgs.lib.getDev pkgs.SDL2}/include/SDL2 -c renderer.cpp -o renderer.o

    # Import the SDL2 runtime shipped with the app and the Windows driver loader.
    # Only symbols referenced by this translation unit need import stubs.
    $cross-nm -u renderer.o | awk '{sub(/^__imp_/, "", $NF); print $NF}' > imports
    import_library() {
      echo EXPORTS > "$1.def"
      grep -E "$2" imports >> "$1.def"
      $cross-dlltool --dllname "$1.dll" --def "$1.def" --output-lib "$1.a"
    }
    import_library SDL2 '^SDL_'
    import_library vulkan-1 '^vk[A-Z]'
    $cross-g++ -shared -static -s -Wl,--no-insert-timestamp renderer.o SDL2.a vulkan-1.a -o ${library}
  '' else ''
    $CXX "''${flags[@]}" -fPIC -shared renderer.cpp $(pkg-config --cflags --libs sdl2 vulkan) -o ${library}
  '');
  installPhase = ''
    install -Dm755 ${library} "$out/lib/${library}"
  '';
}
