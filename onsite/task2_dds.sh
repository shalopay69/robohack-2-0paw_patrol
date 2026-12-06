#!/bin/bash
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
if [[ "$RMW_IMPLEMENTATION" == rmw_cyclonedds_cpp && -z "${CYCLONEDDS_URI:-}" &&
      -n "${DDS_INTERFACES:-}${DDS_PEERS:-}" ]]; then
    IFS=, read -ra task2_interfaces <<< "${DDS_INTERFACES:-}"
    IFS=, read -ra task2_peers <<< "${DDS_PEERS:-}"
    for task2_address in "${task2_interfaces[@]}" "${task2_peers[@]}"; do
        if [[ ! "$task2_address" =~ ^[a-zA-Z0-9._:-]+$ ]]; then
            echo "Invalid DDS interface or peer: $task2_address" >&2
            return 2
        fi
    done
    task2_dds_config=$(mktemp /tmp/go1-cyclonedds.XXXXXX)
    {
        printf '%s\n' '<CycloneDDS><Domain Id="any"><General><Interfaces>'
        if (("${#task2_interfaces[@]}" == 0)); then
            printf '%s\n' '<NetworkInterface autodetermine="true"/>'
        fi
        for task2_interface in "${task2_interfaces[@]}"; do
            printf '<NetworkInterface name="%s"/>\n' "$task2_interface"
        done
        printf '%s\n' '</Interfaces></General><Discovery><ParticipantIndex>auto</ParticipantIndex><Peers>'
        printf '%s\n' '<Peer address="localhost"/>'
        for task2_peer in "${task2_peers[@]}"; do
            printf '<Peer address="%s"/>\n' "$task2_peer"
        done
        printf '%s\n' '</Peers></Discovery></Domain></CycloneDDS>'
    } > "$task2_dds_config"
    export CYCLONEDDS_URI="file://$task2_dds_config"
fi
