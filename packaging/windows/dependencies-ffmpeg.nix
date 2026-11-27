{ pkgs ? import <nixpkgs> {} }:
let
  windows = pkgs.pkgsCross.mingw-msvcrt-x86_64;
in
windows.stdenv.mkDerivation {
  pname = "driving-lab-windows-ffmpeg";
  version = "9.0.2";
  src = pkgs.fetchurl {
    url = "https://ffmpeg.org/releases/ffmpeg-9.0.2.tar.xz";
    sha256 = "8c3850283eb25fa026482078a04051e0be17347b09ef81a0849bec15a96e002e";
  };
  depsBuildBuild = [ pkgs.stdenv.cc ];
  buildInputs = [ windows.windows.mcfgthreads ];
  enableParallelBuilding = true;
  # car_mixer pipes seven local audio formats into FFmpeg and reads stereo float32 PCM.
  configurePhase = ''
    runHook preConfigure
    ./configure --prefix=/ --cross-prefix=x86_64-w64-mingw32- --arch=x86_64 \
      --target-os=mingw32 --enable-cross-compile --disable-autodetect \
      --disable-everything --disable-network --disable-doc --disable-debug \
      --disable-x86asm --disable-avdevice --disable-swscale --disable-ffprobe \
      --disable-ffplay --enable-shared --disable-static --enable-ffmpeg \
      --enable-protocol=pipe --enable-demuxer=wav,mp3,flac,ogg,aac,mov \
      '--enable-decoder=pcm_*,adpcm_*,mp3,mp3float,flac,vorbis,opus,aac,aac_fixed,alac' \
      --enable-parser=flac,opus,vorbis,aac,mpegaudio --enable-muxer=pcm_f32le \
      --enable-encoder=pcm_f32le --enable-filter=aresample,anull,aformat \
      --extra-ldflags=-static-libgcc
    runHook postConfigure
  '';
  installPhase = ''
    runHook preInstall
    mkdir -p "$out/bin" "$out/share/licenses"
    cp ffmpeg.exe lib*/*-[0-9]*.dll "$out/bin/"
    cp COPYING.LGPLv2.1 "$out/share/licenses/FFmpeg.txt"
    runHook postInstall
  '';
}
