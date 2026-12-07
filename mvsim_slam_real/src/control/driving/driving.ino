// 최대 입력 문자 수
const unsigned int MAX_INPUT = 15;

// 핀 번호 변수
const int STEERING_1 = 2;
const int STEERING_2 = 3;
const int FORWARD_RIGHT_1 = 5;
const int FORWARD_RIGHT_2 = 4;
const int FORWARD_LEFT_1 = 7;
const int FORWARD_LEFT_2 =6;
const int POT = A5;

// 조향 속도 상수
const int STEERING_SPEED = 128;
static_assert(STEERING_SPEED > 0 && STEERING_SPEED <= 255,
              "STEERING_SPEED must be a valid 8-bit PWM duty (1..255)");

// 가변저항 값 범위
const int resistance_most_left = 330;
// 630
const int resistance_most_right = 404;
//481

// 조향 최대 단계 수 (한 쪽 기준)
const int MAX_STEERING_STEP = 7;

// 제어 상태 변수
int angle = 0, resistance = 0, mapped_resistance = 0;
int left_speed = 0, right_speed = 0;

// 명령 주기 제한 변수
unsigned long lastCommandTime = 0; // 마지막 명령 처리 시간
const unsigned int COMMAND_INTERVAL = 50; // 명령 처리 간 최소 대기 시간(ms)
const unsigned long COMMAND_TIMEOUT_MS = 300;
unsigned long lastReceivedCommandTime = 0;
bool commandReceived = false;

// 함수 선언
void steerRight();
void steerLeft();
void maintainSteering();
void setLeftMotorSpeed(int speed);
void setRightMotorSpeed(int speed);
void processIncomingByte(const byte inByte);
void processData(const char *data);

void setup() {
    Serial.begin(115200);

    // 핀 모드 설정
    pinMode(POT, INPUT);
    pinMode(STEERING_1, OUTPUT);
    pinMode(STEERING_2, OUTPUT);
    pinMode(FORWARD_RIGHT_1, OUTPUT);
    pinMode(FORWARD_RIGHT_2, OUTPUT);
    pinMode(FORWARD_LEFT_1, OUTPUT);
    pinMode(FORWARD_LEFT_2, OUTPUT);
}

void loop() {
    // 직렬 데이터 처리
    while (Serial.available() > 0) {
        processIncomingByte(Serial.read());
    }

    const unsigned long currentTime = millis();
    if (!commandReceived || currentTime - lastReceivedCommandTime >= COMMAND_TIMEOUT_MS) {
        commandReceived = false;
        left_speed = right_speed = 0;
        maintainSteering();
        setLeftMotorSpeed(0);
        setRightMotorSpeed(0);
        return;
    }

    // 일정 시간 간격으로만 제어 명령 실행
    if (currentTime - lastCommandTime >= COMMAND_INTERVAL) {
        // 포텐셔미터 값을 읽어 조향 계산
        resistance = analogRead(POT);
        mapped_resistance = map(resistance, resistance_most_left, resistance_most_right, -MAX_STEERING_STEP, MAX_STEERING_STEP + 1);

        // 조향 상태에 따라 동작 제어
        if (mapped_resistance == angle) {
            maintainSteering();
        } else if (mapped_resistance > angle) {
            steerLeft();
        } else {
            steerRight();
        }

        // 모터 속도 설정
        setLeftMotorSpeed(left_speed);
        setRightMotorSpeed(right_speed);

        // 마지막 명령 시간 갱신
        lastCommandTime = currentTime;
    }
}

// 조향 제어 함수
void steerRight() {
    analogWrite(STEERING_1, STEERING_SPEED);
    analogWrite(STEERING_2, LOW);
}

void steerLeft() {
    analogWrite(STEERING_1, LOW);
    analogWrite(STEERING_2, STEERING_SPEED);
}

void maintainSteering() {
    analogWrite(STEERING_1, LOW);
    analogWrite(STEERING_2, LOW);
}

// 모터 속도 설정 함수
void setLeftMotorSpeed(int speed) {
    if (speed > 0) {
        analogWrite(FORWARD_LEFT_1, speed);
        analogWrite(FORWARD_LEFT_2, LOW);
    } else {
        analogWrite(FORWARD_LEFT_1, LOW);
        analogWrite(FORWARD_LEFT_2, (-1) * speed);
    }
}

void setRightMotorSpeed(int speed) {
    if (speed > 0) {
        analogWrite(FORWARD_RIGHT_1, speed);
        analogWrite(FORWARD_RIGHT_2, LOW);
    } else {
        analogWrite(FORWARD_RIGHT_1, LOW);
        analogWrite(FORWARD_RIGHT_2, (-1) * speed);
    }
}

// 직렬 데이터 처리
void processIncomingByte(const byte inByte) {
    static char input_line[MAX_INPUT];
    static unsigned int input_pos = 0;
    static bool overflow = false;

    switch (inByte) {
        case '\n':
            if (!overflow) {
                input_line[input_pos] = 0;
                processData(input_line);
            }
            input_pos = 0; // 버퍼 초기화
            overflow = false;
            break;

        case '\r':
            break; // 캐리지 리턴 무시

        default:
            if (input_pos < (MAX_INPUT - 1)) {
                input_line[input_pos++] = inByte;
            } else {
                overflow = true;
            }
            break;
    }
}

// 데이터 패킷 처리
void processData(const char *data) {
    int sIndex = -1, lIndex = -1, rIndex = -1;

    // 명령 파싱
    for (int i = 0; data[i] != '\0'; i++) {
        if (data[i] == 's') sIndex = i;
        else if (data[i] == 'l') lIndex = i;
        else if (data[i] == 'r') rIndex = i;
    }

    if (sIndex != 0 || lIndex <= 1 || rIndex <= lIndex + 1) {
        return;
    }
    char *end;
    const long newAngle = strtol(data + sIndex + 1, &end, 10);
    if (end != data + lIndex || newAngle < -MAX_STEERING_STEP || newAngle > MAX_STEERING_STEP) {
        return;
    }
    const long newLeftSpeed = strtol(data + lIndex + 1, &end, 10);
    if (end != data + rIndex || newLeftSpeed < -255 || newLeftSpeed > 255) {
        return;
    }
    const long newRightSpeed = strtol(data + rIndex + 1, &end, 10);
    if (end == data + rIndex + 1 || *end != '\0' || newRightSpeed < -255 || newRightSpeed > 255) {
        return;
    }
    angle = newAngle;
    left_speed = newLeftSpeed;
    right_speed = newRightSpeed;
    lastReceivedCommandTime = millis();
    commandReceived = true;
}
