{
  config,
  lib,
  pkgs,
  ...
}:

let
  drives = {
    IT = "0ALKKr0c8-WhEUk9PVA";
    Theming = "0AOx650YleUwZUk9PVA";
  };

  syncServices = lib.mapAttrs' (
    name: id:
    lib.nameValuePair "fluufff-gdrive-sync-${name}" {
      description = "Backup Fluufff Google Drive ${name} to ZFS";

      serviceConfig = {
        Type = "oneshot";

        ExecStart = ''
          ${pkgs.rclone}/bin/rclone sync \
            --config /warm-1/fluufff/rclone.conf \
            --drive-root-folder-id ${lib.escapeShellArg id} \
            fluufff-gdrive: \
            ${lib.escapeShellArg "/warm-1/fluufff/gdrive/${name}"}
        '';
      };
    }
  ) drives;
in
{
  environment.systemPackages = with pkgs; [
    rclone
  ];

  systemd.services = syncServices;

  systemd.targets.fluufff-gdrive-sync = {
    description = "Backup all Fluufff Google Drives";

    wants = map (name: "fluufff-gdrive-sync-${name}.service") (builtins.attrNames drives);
  };

  systemd.timers.fluufff-gdrive-sync = {
    wantedBy = [ "timers.target" ];

    timerConfig = {
      OnCalendar = "hourly";
      Persistent = true;
      RandomizedDelaySec = "10m";

      Unit = "fluufff-gdrive-sync.target";
    };
  };
}
