#include <Arduino.h>
#include <btstack.h>

static btstack_packet_callback_registration_t hci_event_callback_registration;
static bd_addr_t dualsense_addr;
static bool found_dualsense = false;
static uint16_t hid_host_cid = 0;

static uint8_t hid_descriptor_storage[500];

// Últimos estados armazenados para detecção de borda
static uint8_t last_lx = 128, last_ly = 128;
static uint8_t last_rx = 128, last_ry = 128;
static uint8_t last_buttons_main = 0;
static uint8_t last_buttons_shoulder = 0;
static uint8_t last_dpad = 8;

static bool last_ps = false;
static bool last_touchpad = false;
static bool last_mute = false;
static bool last_touch1_active = false;
static uint16_t last_touch1_x = 0;
static uint16_t last_touch1_y = 0;
static unsigned long last_touch_led_update = 0;

static uint8_t last_battery_pct = 0xFF;
static uint8_t last_battery_status = 0xFF;

static uint8_t ds_seq = 0;
static uint8_t cur_r = 0, cur_g = 255, cur_b = 255;
static uint8_t cur_player_leds = 0x04; // Padrão: Jogador 1 (LED central)
static uint8_t cur_mute_led = 0;       // 0: Desligado, 1: Aceso (Laranja), 2: Pulsando
static unsigned long beep_end_time = 0;
static bool is_beeping = false;

// Calcula CRC32 do DualSense (inclui o prefixo Bluetooth 0xA2)
static uint32_t dualsense_crc32(uint8_t seed, const uint8_t *data, size_t len)
{
  uint32_t crc = 0xFFFFFFFF;
  crc ^= seed;
  for (int i = 0; i < 8; i++)
  {
    crc = (crc >> 1) ^ (0xEDB88320 & (-(crc & 1)));
  }
  for (size_t i = 0; i < len; i++)
  {
    crc ^= data[i];
    for (int j = 0; j < 8; j++)
    {
      crc = (crc >> 1) ^ (0xEDB88320 & (-(crc & 1)));
    }
  }
  return ~crc;
}

// Envia comando para alterar o LED RGB, vibração, Player LEDs e LED Mute
static void dualsense_set_output(uint8_t r, uint8_t g, uint8_t b, uint8_t left_motor = 0, uint8_t right_motor = 0, uint8_t player_leds = 0xFF, uint8_t mute_led = 0xFF)
{
  cur_r = r;
  cur_g = g;
  cur_b = b;
  if (player_leds != 0xFF)
  {
    cur_player_leds = player_leds;
  }
  if (mute_led != 0xFF)
  {
    cur_mute_led = mute_led;
  }

  if (hid_host_cid == 0)
    return;

  uint8_t full_report[78];
  memset(full_report, 0, sizeof(full_report));

  // --- ESTRUTURA DO REPORT 0x31 ---
  full_report[0] = 0x31;          // Report ID
  full_report[1] = (ds_seq << 4); // Sequence tag
  ds_seq = (ds_seq + 1) & 0x0F;

  full_report[2] = 0x10; // Tag Bluetooth obrigatória (DS_OUTPUT_TAG)
  full_report[3] = 0x03; // valid_flag0: 0x01 (compatible vibration) | 0x02 (haptics)
  full_report[4] = 0x15; // valid_flag1: Bit 0 (0x01 = Mic Mute) | Bit 2 (0x04 = Lightbar RGB) | Bit 4 (0x10 = Player LEDs)

  // Motores de vibração (0 a 255)
  full_report[5] = right_motor; // Motor direito (leve / rápido)
  full_report[6] = left_motor;  // Motor esquerdo (pesado / forte)

  // LED Laranja do Botão Mute (0 = Off, 1 = Solid ON, 2 = Breathing)
  full_report[11] = cur_mute_led;
  full_report[41] = 0x02; // valid_flag2: Bit 1 (0x02) = Habilita Lightbar Setup

  // Iluminação contínua (controle direto sem fade)
  full_report[44] = 0x02; // Lightbar Setup: 0x02 = Light ON

  // LEDs de Jogador (Abaixo do Touchpad) - bits 0 a 4 (Offset oficial BT: Byte 46)
  full_report[46] = cur_player_leds;

  // Cores RGB (Offsets oficiais do DualSense BT Report 0x31)
  full_report[47] = r; // Red
  full_report[48] = g; // Green
  full_report[49] = b; // Blue

  // O DualSense exige o prefixo Bluetooth 0xA2 no cálculo do CRC32
  uint32_t crc = dualsense_crc32(0xA2, full_report, 74);

  full_report[74] = (uint8_t)(crc & 0xFF);
  full_report[75] = (uint8_t)((crc >> 8) & 0xFF);
  full_report[76] = (uint8_t)((crc >> 16) & 0xFF);
  full_report[77] = (uint8_t)((crc >> 24) & 0xFF);

  // Passamos &full_report[1] e tamanho (77) para evitar duplicar o Report ID no BTstack
  uint8_t status = hid_host_send_report(hid_host_cid, 0x31, &full_report[1], sizeof(full_report) - 1);

  if (status != 0)
  {
    Serial.printf("[HID] Erro ao enviar pacote no canal Interrupt (0x%02X)\n", status);
  }
  else
  {
    Serial.printf("[HID] LED atualizado -> R:%d G:%d B:%d\n", r, g, b);
  }
}

// Define o número do jogador (1 a 4) ou 0 para desligar
static void dualsense_set_player(uint8_t player)
{
  uint8_t mask = 0x00;
  switch (player)
  {
  case 1:
    mask = 0x04; // - - ● - -
    break;
  case 2:
    mask = 0x0A; // - ● - ● -
    break;
  case 3:
    mask = 0x15; // ● - ● - ●
    break;
  case 4:
    mask = 0x1B; // ● ● - ● ●
    break;
  default:
    mask = 0x00; // Todos apagados
    break;
  }
  dualsense_set_output(cur_r, cur_g, cur_b, 0, 0, mask);
  Serial.printf("[PLAYER] Definido para Jogador %d (Mask: 0x%02X)\n", player, mask);
}

// Simula um "bip / clique audível" através de um pulso de alta frequência no motor direito
static void dualsense_beep(uint16_t duration_ms = 45)
{
  is_beeping = true;
  beep_end_time = millis() + duration_ms;
  dualsense_set_output(cur_r, cur_g, cur_b, 0, 255, cur_player_leds, cur_mute_led);
}

static void parse_dualsense_report(const uint8_t *packet, uint16_t size)
{
  if (size < 3)
    return;

  // Se o primeiro byte for o header da transação BTstack HID (0xA1), avança 1 byte
  const uint8_t *data = packet;
  if (packet[0] == 0xA1)
  {
    data = &packet[1];
    size--;
  }

  uint8_t report_id = data[0];

  uint8_t lx = 128, ly = 128, rx = 128, ry = 128;
  uint8_t l2_trigger = 0, r2_trigger = 0;
  uint8_t buttons_main = 0;     // Quadrado, X, Círculo, Triângulo + D-Pad
  uint8_t buttons_shoulder = 0; // L1, R1, Share, Options, L3, R3
  uint8_t special_byte = 0;     // PS, Touchpad, Mute

  if (report_id == 0x31 && size >= 12)
  {
    // MODO 0x31 (Pacote Estendido Bluetooth)
    lx = data[2];
    ly = data[3];
    rx = data[4];
    ry = data[5];
    l2_trigger = data[6];
    r2_trigger = data[7];
    // data[8] é o sequence counter do controle, os botões começam em data[9]:
    buttons_main = data[9];      // Quadrado, X, Círculo, Triângulo + D-Pad
    buttons_shoulder = data[10]; // L1, R1, L2, R2, Create, Options, L3, R3
    special_byte = data[11];     // PS, Touchpad, Mute

    // --- LEITURA DO TOUCHPAD (Bytes 34 a 37 para Dedo 1) ---
    if (size >= 38)
    {
      bool touch1_active = !(data[34] & 0x80); // Bit 7 em 0 indica dedo encostado
      if (touch1_active)
      {
        uint16_t touch1_x = (uint16_t)data[35] | (((uint16_t)(data[36] & 0x0F)) << 8);
        uint16_t touch1_y = (uint16_t)(data[36] >> 4) | (((uint16_t)data[37]) << 4);

        if (!last_touch1_active)
        {
          Serial.printf(">>> Touchpad: Dedo ENCOSTOU -> X: %d | Y: %d <<<\n", touch1_x, touch1_y);
          last_touch1_x = touch1_x;
          last_touch1_y = touch1_y;
        }
        else if (abs((int)touch1_x - (int)last_touch1_x) > 20 || abs((int)touch1_y - (int)last_touch1_y) > 20)
        {
          Serial.printf("Touchpad Arrasto -> X: %d | Y: %d\n", touch1_x, touch1_y);
          last_touch1_x = touch1_x;
          last_touch1_y = touch1_y;
        }

        // Atualiza a cor do LED de acordo com a posição do dedo (X -> Red, Y -> Blue)
        if (millis() - last_touch_led_update >= 40)
        {
          last_touch_led_update = millis();
          uint8_t r = (uint8_t)map(constrain(touch1_x, 0, 1920), 0, 1920, 0, 255);
          uint8_t b = (uint8_t)map(constrain(touch1_y, 0, 1080), 0, 1080, 0, 255);
          dualsense_set_output(r, 0, b, 0, 0);
        }
      }
      else if (last_touch1_active)
      {
        Serial.println(">>> Touchpad: Dedo LEVANTOU <<<");
      }
      last_touch1_active = touch1_active;
    }

    // --- LEITURA DA BATERIA (Bytes 43 e 44 no Report 0x31) ---
    if (size >= 45)
    {
      uint8_t raw_capacity = data[43] & 0x0F;
      uint8_t raw_status = data[44];

      // Escala oficial de capacidade de 0 a 10 (0% a 100%)
      if (raw_capacity <= 10)
      {
        uint8_t battery_pct = raw_capacity * 10;

        if (battery_pct != last_battery_pct || raw_status != last_battery_status)
        {
          last_battery_pct = battery_pct;
          last_battery_status = raw_status;

          bool is_charging = (raw_status & 0x10) || (data[43] & 0x10);
          const char *status_str = (raw_capacity == 10 && is_charging) ? "Carga Completa" : is_charging ? "Carregando (USB)"
                                                                                                        : "Em uso (Bateria)";
          Serial.printf("[BATERIA] Nivel: %d%% | Status: %s (Raw: 0x%02X / 0x%02X)\n", battery_pct, status_str, data[43], raw_status);
        }
      }
    }
  }
  else if (report_id == 0x01 && size >= 8)
  {
    // MODO 0x01 (Pacote Básico HID pré-ativação do LED)
    lx = data[1];
    ly = data[2];
    rx = data[3];
    ry = data[4];
    buttons_main = data[5];
    buttons_shoulder = data[6];
    special_byte = data[7];
  }
  else
  {
    return; // Descarta pacotes de handshake incompletos
  }

  // --- MÁSCARAS DOS BOTÕES PRINCIPAIS ---
  uint8_t dpad = buttons_main & 0x0F; // Bits 0..3 contêm a direção do D-Pad (0..7, 8 = Solto)
  bool square = (buttons_main & 0x10) != 0;
  bool cross = (buttons_main & 0x20) != 0;
  bool circle = (buttons_main & 0x40) != 0;
  bool triangle = (buttons_main & 0x80) != 0;

  // --- MÁSCARAS DOS OMBROS E MENUS ---
  bool l1 = (buttons_shoulder & 0x01) != 0;
  bool r1 = (buttons_shoulder & 0x02) != 0;
  bool l2_btn = (buttons_shoulder & 0x04) != 0;
  bool r2_btn = (buttons_shoulder & 0x08) != 0;
  bool share = (buttons_shoulder & 0x10) != 0;
  bool options = (buttons_shoulder & 0x20) != 0;
  bool l3 = (buttons_shoulder & 0x40) != 0;
  bool r3 = (buttons_shoulder & 0x80) != 0;

  // --- MÁSCARAS DOS BOTÕES ESPECIAIS ---
  bool ps_btn = (special_byte & 0x01) != 0;
  bool touchpad = (special_byte & 0x02) != 0;
  bool mute = (special_byte & 0x04) != 0;

  digitalWrite(LED_BUILTIN, cross ? HIGH : LOW);

  // --- D-PAD (DIRECIONAIS) ---
  if (dpad != last_dpad)
  {
    switch (dpad)
    {
    case 0:
      Serial.println(">>> D-Pad: CIMA -> Player 1 <<<");
      dualsense_set_player(1);
      break;
    case 1:
      Serial.println(">>> D-Pad: CIMA-DIREITA <<<");
      break;
    case 2:
      Serial.println(">>> D-Pad: DIREITA -> Player 2 <<<");
      dualsense_set_player(2);
      break;
    case 3:
      Serial.println(">>> D-Pad: BAIXO-DIREITA <<<");
      break;
    case 4:
      Serial.println(">>> D-Pad: BAIXO -> Player 3 <<<");
      dualsense_set_player(3);
      break;
    case 5:
      Serial.println(">>> D-Pad: BAIXO-ESQUERDA <<<");
      break;
    case 6:
      Serial.println(">>> D-Pad: ESQUERDA -> Player 4 <<<");
      dualsense_set_player(4);
      break;
    case 7:
      Serial.println(">>> D-Pad: CIMA-ESQUERDA <<<");
      break;
    default:
      break; // 8 = Nenhum botão direciona pressionado
    }
    last_dpad = dpad;
  }

  // --- BORDAS / PRESSIONAMENTO DOS ESPECIAIS ---
  if (ps_btn && !last_ps)
  {
    if (last_battery_pct == 0xFF)
    {
      Serial.println(">>> Botão PS: Aguardando leitura da bateria... <<<");
    }
    else
    {
      bool is_charging = (last_battery_status & 0x10);
      const char *status_str = (last_battery_pct == 100 && is_charging) ? "Carga Completa" : is_charging ? "Carregando (USB)"
                                                                                                         : "Em uso (Bateria)";
      Serial.printf(">>> Botão PS: Bateria em %d%% [%s] <<<\n", last_battery_pct, status_str);
    }
  }
  if (touchpad && !last_touchpad)
    Serial.println(">>> Clique do Touchpad PRESSIONADO! <<<");
  if (mute && !last_mute)
  {
    uint8_t next_mute = (cur_mute_led == 0) ? 1 : 0;
    dualsense_set_output(cur_r, cur_g, cur_b, 0, 0, 0xFF, next_mute);
    Serial.printf(">>> Botão MUTE -> LED %s <<<\n", next_mute ? "LIGADO (Laranja)" : "DESLIGADO");
  }

  last_ps = ps_btn;
  last_touchpad = touchpad;
  last_mute = mute;

  // --- BOTÕES DE OMBRO E MENUS ---
  if (buttons_shoulder != last_buttons_shoulder)
  {
    if (l1 && !(last_buttons_shoulder & 0x01))
      Serial.println(">>> L1 PRESSIONADO! <<<");
    if (r1 && !(last_buttons_shoulder & 0x02))
      Serial.println(">>> R1 PRESSIONADO! <<<");
    if (l2_btn && !(last_buttons_shoulder & 0x04))
      Serial.println(">>> L2 (Digital) PRESSIONADO! <<<");
    if (r2_btn && !(last_buttons_shoulder & 0x08))
      Serial.println(">>> R2 (Digital) PRESSIONADO! <<<");
    if (share && !(last_buttons_shoulder & 0x10))
      Serial.println(">>> Create/Share PRESSIONADO! <<<");
    if (options && !(last_buttons_shoulder & 0x20))
      Serial.println(">>> Options PRESSIONADO! <<<");
    if (l3 && !(last_buttons_shoulder & 0x40))
      Serial.println(">>> L3 PRESSIONADO! <<<");
    if (r3 && !(last_buttons_shoulder & 0x80))
      Serial.println(">>> R3 PRESSIONADO! <<<");
    last_buttons_shoulder = buttons_shoulder;
  }

  // --- BOTÕES PRINCIPAIS, TROCA DE LED E VIBRAÇÃO ---
  if ((buttons_main & 0xF0) != (last_buttons_main & 0xF0))
  {
    if (cross && !(last_buttons_main & 0x20))
    {
      Serial.println(">>> Botão X (Cross) -> LED Azul + Rumble Forte <<<");
      dualsense_beep(50);                      // Emite um clique audível rápido
      dualsense_set_output(0, 0, 255, 255, 0); // Motor esquerdo pesado
    }
    if (square && !(last_buttons_main & 0x10))
    {
      Serial.println(">>> Botão Quadrado -> LED Roxo + Rumble Leve <<<");
      dualsense_set_output(255, 0, 255, 0, 255); // Motor direito leve
    }
    if (circle && !(last_buttons_main & 0x40))
    {
      Serial.println(">>> Botão Círculo -> LED Vermelho + Rumble Total <<<");
      dualsense_set_output(255, 0, 0, 255, 255); // Ambos os motores
    }
    if (triangle && !(last_buttons_main & 0x80))
    {
      Serial.println(">>> Botão Triângulo -> LED Verde + Rumble Médio <<<");
      dualsense_set_output(0, 255, 0, 150, 150); // Ambos em média intensidade
    }
    // Se todos os botões de ação forem soltos, cessa a vibração
    if ((buttons_main & 0xF0) == 0 && (last_buttons_main & 0xF0) != 0)
    {
      dualsense_set_output(cur_r, cur_g, cur_b, 0, 0);
    }
    last_buttons_main = buttons_main;
  }

  // --- MONITORAMENTO DOS ANALÓGICOS (DEADZONE = 15) ---
  if (abs((int)lx - (int)last_lx) > 3 || abs((int)ly - (int)last_ly) > 3)
  {
    if (abs((int)lx - 128) > 15 || abs((int)ly - 128) > 15)
    {
      Serial.printf("Analógico Esquerdo -> X: %d | Y: %d\n", lx, ly);
    }
    last_lx = lx;
    last_ly = ly;
  }

  if (abs((int)rx - (int)last_rx) > 3 || abs((int)ry - (int)last_ry) > 3)
  {
    if (abs((int)rx - 128) > 15 || abs((int)ry - 128) > 15)
    {
      Serial.printf("Analógico Direito -> X: %d | Y: %d\n", rx, ry);
    }
    last_rx = rx;
    last_ry = ry;
  }
}

// Handler de eventos do HID Host
static void hid_host_packet_handler(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size)
{
  if (packet_type == HCI_EVENT_PACKET)
  {
    uint8_t event = hci_event_packet_get_type(packet);

    if (event == HCI_EVENT_HID_META)
    {
      uint8_t subevent = hci_event_hid_meta_get_subevent_code(packet);

      switch (subevent)
      {
      case HID_SUBEVENT_CONNECTION_OPENED:
        if (hid_subevent_connection_opened_get_status(packet) == ERROR_CODE_SUCCESS)
        {
          hid_host_cid = hid_subevent_connection_opened_get_hid_cid(packet);
          Serial.println("\n==============================================");
          Serial.println("DUALSENSE CONECTADO COM SUCESSO!");
          Serial.println("==============================================\n");
          dualsense_set_output(0, 255, 255, 0, 0, 0x04, 0); // Ciano + Player 1 + Mute Desligado
        }
        else
        {
          Serial.printf("Falha na conexão HID: 0x%02x\n",
                        hid_subevent_connection_opened_get_status(packet));
          found_dualsense = false;
          gap_inquiry_start(0x08);
        }
        break;

      case HID_SUBEVENT_CONNECTION_CLOSED:
        Serial.println("Controle desconectado. Reiniciando busca...");
        hid_host_cid = 0;
        found_dualsense = false;
        gap_inquiry_start(0x08);
        break;

      case HID_SUBEVENT_REPORT:
      {
        const uint8_t *report = hid_subevent_report_get_report(packet);
        uint16_t report_len = hid_subevent_report_get_report_len(packet);
        parse_dualsense_report(report, report_len);
        break;
      }

      default:
        break;
      }
    }
  }
}

// Handler principal do BTstack (GAP / HCI)
static void hci_packet_handler(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size)
{
  if (packet_type == HCI_EVENT_PACKET)
  {
    uint8_t event = hci_event_packet_get_type(packet);

    switch (event)
    {
    case BTSTACK_EVENT_STATE:
      if (btstack_event_state_get_state(packet) == HCI_STATE_WORKING)
      {
        Serial.println("Buscando dispositivos Bluetooth no ar...");
        Serial.println(">> Coloque o DualSense em modo de pareamento (Share/Create + PS ate piscar duplo) <<");
        gap_inquiry_start(0x08);
      }
      break;

    case GAP_EVENT_INQUIRY_RESULT:
    {
      bd_addr_t addr;
      gap_event_inquiry_result_get_bd_addr(packet, addr);
      uint32_t class_of_device = gap_event_inquiry_result_get_class_of_device(packet);

      if (!found_dualsense && ((class_of_device & 0x000500) == 0x000500 || (class_of_device & 0x002500) == 0x002500))
      {
        Serial.printf(">>> Gamepad detectado! Conectando ao MAC %s ...\n", bd_addr_to_str(addr));
        found_dualsense = true;
        gap_inquiry_stop();
        memcpy(dualsense_addr, addr, 6);

        hid_host_connect(dualsense_addr, HID_PROTOCOL_MODE_REPORT, &hid_host_cid);
      }
      break;
    }

    case GAP_EVENT_INQUIRY_COMPLETE:
      if (!found_dualsense)
      {
        Serial.println("Nenhum controle encontrado neste ciclo. Buscando novamente...");
        gap_inquiry_start(0x08);
      }
      break;

    case HCI_EVENT_PIN_CODE_REQUEST:
    {
      bd_addr_t event_addr;
      hci_event_pin_code_request_get_bd_addr(packet, event_addr);
      gap_pin_code_response(event_addr, "0000");
      break;
    }

    case HCI_EVENT_USER_CONFIRMATION_REQUEST:
    {
      bd_addr_t event_addr;
      hci_event_user_confirmation_request_get_bd_addr(packet, event_addr);
      gap_ssp_confirmation_response(event_addr);
      break;
    }

    default:
      break;
    }
  }
}

void setup()
{
  Serial.begin(115200);

  unsigned long start = millis();
  while (!Serial && (millis() - start < 4000))
  {
    delay(10);
  }

  pinMode(LED_BUILTIN, OUTPUT);
  Serial.println("\n--- Pico W PS5 Controller Receiver (HID Host) ---");

  l2cap_init();
  sdp_init();
  sm_init();

  hid_host_init(hid_descriptor_storage, sizeof(hid_descriptor_storage));
  hid_host_register_packet_handler(&hid_host_packet_handler);

  hci_event_callback_registration.callback = &hci_packet_handler;
  hci_add_event_handler(&hci_event_callback_registration);

  hci_power_control(HCI_POWER_ON);
}

void loop()
{
  if (is_beeping && millis() >= beep_end_time)
  {
    is_beeping = false;
    dualsense_set_output(cur_r, cur_g, cur_b, 0, 0, cur_player_leds, cur_mute_led);
  }
  delay(10);
}