{
  description = "Development environment for the Bello hardware stack";

  inputs.nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
  # GStreamer 1.28.9 fixes unixfdsink shutdown during camera reconnect.
  inputs.nixpkgs-gstreamer.url = "github:NixOS/nixpkgs/e713fda5ec9fad59317d86214b1ee646a11896ea";
  inputs.nixpkgs-mujoco.url = "github:NixOS/nixpkgs/9cce9960f7713df637ba979dd574e257d404fac1";

  outputs = { self, nixpkgs, nixpkgs-gstreamer, nixpkgs-mujoco }:
    let
      systems = [ "x86_64-linux" "aarch64-linux" "aarch64-darwin" ];
      forAllSystems = nixpkgs.lib.genAttrs systems;
    in {
      devShells = forAllSystems (system:
        let
          pkgs = import nixpkgs { inherit system; };
          mujoco = nixpkgs-mujoco.legacyPackages.${system}.mujoco;
          inherit (pkgs.stdenv.hostPlatform) isLinux;
          mediaPlugins = with nixpkgs-gstreamer.legacyPackages.${system}.gst_all_1; [ gstreamer gst-plugins-base gst-plugins-good gst-plugins-bad ];
          runtimeLibraries = [
            pkgs.stdenv.cc.cc.lib
            pkgs.libglvnd
            pkgs.mesa
            mujoco
          ];
        in {
          default = pkgs.mkShell ({
            packages = with pkgs; [
              cargo
              rustc
              rustfmt
              clippy
              protobuf
              pkg-config
              grpcurl
              buf
              (python3.withPackages (python: with python; [
                grpcio
                grpcio-tools
                hatchling
                mypy
                pytest
              ]))
              ruff
              uv
            ] ++ mediaPlugins ++ pkgs.lib.optionals isLinux [
              pkgs.can-utils
              pkgs.ffmpeg
              pkgs.iproute2
              mujoco
            ];
            GST_PLUGIN_SYSTEM_PATH_1_0 = pkgs.lib.makeSearchPath "lib/gstreamer-1.0" mediaPlugins;
            RUST_BACKTRACE = "1";
            # Path flakes copy in-tree Cargo artifacts into the Nix store.
            shellHook = ''
              export CARGO_TARGET_DIR="''${XDG_CACHE_HOME:-''${HOME}/.cache}/bello-stack/cargo-target"
            '' + pkgs.lib.optionalString isLinux ''
              export __EGL_VENDOR_LIBRARY_DIRS="''${__EGL_VENDOR_LIBRARY_DIRS:-${pkgs.mesa}/share/glvnd/egl_vendor.d}"
              export LD_LIBRARY_PATH="${pkgs.lib.makeLibraryPath runtimeLibraries}:''${LD_LIBRARY_PATH:-}"
            '';
          } // pkgs.lib.optionalAttrs isLinux {
            LIBCLANG_PATH = "${pkgs.llvmPackages.libclang.lib}/lib";
            BINDGEN_EXTRA_CLANG_ARGS = "-isystem ${pkgs.linuxHeaders}/include -isystem ${pkgs.glibc.dev}/include";
            MUJOCO_DYNAMIC_LINK_DIR = assert mujoco.version == "3.17.0";
              "${pkgs.lib.getLib mujoco}/lib";
          });
        });
    };
}
