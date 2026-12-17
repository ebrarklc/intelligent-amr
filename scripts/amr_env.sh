# intelligent-amr ortami. Kullanim: source ~/intelligent-amr/scripts/amr_env.sh
# Sistem ayarlarina dokunmaz; yalnizca bu terminali etkiler.
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

# Fast DDS yalnizca loopback + bu makinenin Wi-Fi/ag adresini kullansin
# (Docker'in 172.17.0.1 karti iki makinede ayni; oradan gonderilen veri kaybolur).
# Beyaz liste YEREL kartlari secer; karsi makinenin IP'sinin burada olmasi gerekmez.
# Modem IP degistirse bile calissin diye adres her source'ta yeniden bulunur.
AMR_IP=$(ip -4 route get 1.1.1.1 2>/dev/null | awk '{for(i=1;i<NF;i++) if($i=="src"){print $(i+1); exit}}')
if [ -n "$AMR_IP" ]; then
  AMR_XML=/tmp/fastdds_amr_$(id -u).xml
  cat > "$AMR_XML" <<EOF
<?xml version="1.0" encoding="UTF-8" ?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>amr_udp</transport_id>
      <type>UDPv4</type>
      <interfaceWhiteList>
        <address>127.0.0.1</address>
        <address>$AMR_IP</address>
      </interfaceWhiteList>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="amr_participant" is_default_profile="true">
    <rtps>
      <userTransports>
        <transport_id>amr_udp</transport_id>
      </userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>
    </rtps>
  </participant>
</profiles>
EOF
  export FASTRTPS_DEFAULT_PROFILES_FILE=$AMR_XML
else
  # ag yoksa sabit dosya (eski yontem)
  export FASTRTPS_DEFAULT_PROFILES_FILE=~/intelligent-amr/scripts/fastdds_amr.xml
fi

source /opt/ros/humble/setup.bash
if [ -f ~/intelligent-amr/ros2_ws/install/setup.bash ]; then
  source ~/intelligent-amr/ros2_ws/install/setup.bash
fi
echo "intelligent-amr ortami hazir (ROS_DOMAIN_ID=$ROS_DOMAIN_ID, IP=${AMR_IP:-yok})"
