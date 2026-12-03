import rclpy
import os
import time
import subprocess
from rclpy.node import Node
import pygame
import wave
import threading
import webrtcvad
import queue
import array
import json
import math
import select
import sys
import tempfile
from utils.voice_capture import UtteranceBuffer, WarmAsrWorker, run_cancellable
from std_msgs.msg import String,UInt16,Bool
from utils.mic_serial import kws_mic
from utils import large_model_interface
from utils.large_model_interface import rec_wav_music_en
from ament_index_python.packages import get_package_share_directory
class ASRNode(Node):
    def __init__(self):
        super().__init__('asr_node')
        # 初始化参数、变量 / Initialize parameters and variables
        self.init_param_config()
        # 初始化语音唤醒 / Initialize keyword spotting (KWS)
        self.kws_init()
        # 初始化ASR模型 / Initialize ASR model
        self.asr_mdoel_init()
        # 初始化语言设置 / Initialize language settings
        self.language_init()
        # 初始化系统声音 / Initialize system sound functionality
        self.system_sound_init()
        # 初始化ROS通信 / Initialize ROS communication
        self.init_ros_comunication()
        # 打印初始化信息 / Log initialization completion
        self.get_logger().info("asr_node Initialization completed")

    def init_ros_comunication(self):
        # 创建蜂鸣器发布者 / Create a publisher for the buzzer
        self.pub_beep = self.create_publisher(UInt16, "beep", 10)
        # 创建ASR发布者，发布转换完成的消息 / Create an ASR publisher to publish conversion results
        self.asr_pub = self.create_publisher(String, "asr", 5)
        # 创建唤醒信息发布者 / Create a publisher for wake-up signals
        self.wakeup_pub = self.create_publisher(Bool, "wakeup", 5)
        # 手动唤醒（调试/无 KWS 模块时）：发布 Bool true 等价于唤醒词触发。
        self.create_subscription(Bool, "wakeup_trigger",
                                 self.wakeup_trigger_cb, 10)

    def wakeup_trigger_cb(self, msg):
        if msg.data:
            self.get_logger().info("Manual wakeup trigger received")
            self.audio_request_queue.put("manual")

    def init_param_config(self):
        self.user_speechdir = os.path.join(get_package_share_directory('largemodel'), "resources_file", "user_speech.wav")
        # 参数声明 / Declare parameters
        self.declare_parameter('VAD_MODE', 1)
        self.declare_parameter('sample_rate', 16000)
        self.declare_parameter('mic_alsa_device', 'plughw:2,0')  # arecord 采集设备
        self.declare_parameter('frame_duration_ms', 30)
        # Hard cap for one wake-word utterance; prevents endless recording.
        self.declare_parameter('max_record_seconds', 6.0)
        self.declare_parameter('silence_duration_ms', 750)
        self.declare_parameter('pre_roll_ms', 300)
        # WebRTC VAD needs an energy floor and a sustained onset on this mic,
        # otherwise room noise opens an utterance and runs to the 6 s cap.
        self.declare_parameter('min_speech_ms', 120)
        self.declare_parameter('speech_rms_threshold', 600.0)
        self.declare_parameter('asr_timeout_s', 10.0)
        self.declare_parameter('wake_reply_audio', True)
        self.declare_parameter('language', 'en')
        self.declare_parameter('use_oline_asr', False) 
        self.declare_parameter('mic_serial_port', "/dev/ttyUSB1")
        self.declare_parameter('mic_index', 0)
        self.declare_parameter("regional_setting", "China")

        # 获取服务器参数 / Get server parameters
        self.VAD_MODE = self.get_parameter('VAD_MODE').get_parameter_value().integer_value
        self.sample_rate = self.get_parameter('sample_rate').get_parameter_value().integer_value
        self.mic_alsa_device = self.get_parameter('mic_alsa_device').get_parameter_value().string_value
        self.frame_duration_ms = self.get_parameter('frame_duration_ms').get_parameter_value().integer_value
        self.max_record_seconds = float(
            self.get_parameter('max_record_seconds').get_parameter_value().double_value)
        self.silence_duration_ms = int(self.get_parameter('silence_duration_ms').value)
        self.pre_roll_ms = int(self.get_parameter('pre_roll_ms').value)
        self.min_speech_ms = int(self.get_parameter('min_speech_ms').value)
        self.speech_rms_threshold = float(
            self.get_parameter('speech_rms_threshold').value)
        self.asr_timeout_s = float(self.get_parameter('asr_timeout_s').value)
        self.wake_reply_audio = bool(self.get_parameter('wake_reply_audio').value)
        self.language = self.get_parameter('language').get_parameter_value().string_value
        self.use_oline_asr = self.get_parameter('use_oline_asr').get_parameter_value().bool_value
        self.mic_serial_port=self.get_parameter('mic_serial_port').get_parameter_value().string_value
        self.mic_index=self.get_parameter('mic_index').get_parameter_value().integer_value
        self.regional_setting = (self.get_parameter("regional_setting").get_parameter_value().string_value)

        self.frame_bytes = int(self.sample_rate * self.frame_duration_ms / 1000) # 音频帧大小 / Audio frame size

        # 大模型接口实例端 / Instance of the large model interface
        self.modelinterface=large_model_interface.model_interface()
        # 初始化 WebRTC VAD / Initialize WebRTC VAD
        self.vad = webrtcvad.Vad()
        self.vad.set_mode(self.VAD_MODE)
        self.current_thread = None  # 唤醒处理线程 / Thread for handling wake-up events
        self.stop_event=threading.Event()
        self.session_lock = threading.Lock()
        self.capture_lock = threading.Lock()

    def main_loop(self):
        while rclpy.ok():
            while self.audio_request_queue.qsize() > 1:  # 只处理最近的一次唤醒请求，防止重复唤醒 / Process only the most recent wake-up request to prevent duplicates
                self.audio_request_queue.get()
            if not self.audio_request_queue.empty():
                self.audio_request_queue.get()
                self.start_wakeup()
            rclpy.spin_once(self, timeout_sec=0.02)

    def start_wakeup(self):
        with self.session_lock:
            self.stop_event.set()
            self.stop_event = threading.Event()
            stop_event = self.stop_event
        self.wakeup_pub.publish(Bool(data=True))
        self.get_logger().info("I'm here")
        # The main ROS thread never waits for playback, recording or the cloud.
        self.current_thread = threading.Thread(
            target=self.kws_handler, args=(stop_event,), daemon=True)
        self.current_thread.start()

    def kws_handler(self, stop_event)->None:
        try:
            self._kws_handler_impl(stop_event)
        except Exception as e:
            if not stop_event.is_set():
                self.get_logger().error(f"Voice handling failed: {e}")
                self._play_prompt(self.error_response, stop_event)

    def _kws_handler_impl(self, stop_event)->None:
        fd, audio_path = tempfile.mkstemp(prefix='robot_voice_', suffix='.wav')
        os.close(fd)
        worker = None
        try:
            # A cancelled capture closes arecord before the next one opens it.
            while not stop_event.is_set():
                if self.capture_lock.acquire(timeout=.05):
                    break
            else:
                return
            try:
                # Overlap the cloud SDK import with the user speaking.
                if (self.regional_setting == 'China' and self.use_oline_asr
                        and not stop_event.is_set()):
                    worker = WarmAsrWorker(self.language, stop_event,
                                           self.asr_timeout_s)
                recorded = self.listen_for_speech(stop_event, audio_path)
            finally:
                self.capture_lock.release()
            if not recorded or stop_event.is_set():
                return
            asr_text = self.ASR_conversion(audio_path, stop_event, worker)
            with self.session_lock:
                if stop_event.is_set() or self.stop_event is not stop_event:
                    return
                if asr_text != 'error' and asr_text:
                    self.get_logger().info(asr_text)
                    self.asr_pub_result(asr_text)
                    return
            self.get_logger().warn('No speech command recognized; please try again')
            self._play_prompt(self.error_response, stop_event)
        finally:
            if worker is not None:
                worker.close()
            os.unlink(audio_path)

    def system_sound_init(self):  # 初始化系统声音相关的功能 / Initialize system sound functionality
        pkg_path=get_package_share_directory('largemodel')
        self.audio_dict={}  # 系统声音字典 / Dictionary of system sounds
        # 提示音实际位于 resources_file/system_vioce/<lang>/，不能放在
        # resources_file 根目录（否则唤醒时 FileNotFoundError）。
        lang_dir = 'zh' if self.language == 'zh' else 'en'
        voice_dir = os.path.join(pkg_path, "resources_file", "system_vioce", lang_dir)
        names = ('longwan-women-1', 'longwan-women-2') \
            if lang_dir == 'zh' else ('longxiaochun-women-1', 'longxiaochun-women-2')
        for name in names:
            path = os.path.join(voice_dir, f"{name}.mp3")
            self.audio_dict[name] = path
            if not os.path.exists(path):
                self.get_logger().warn(f"Prompt audio missing: {path}")
        # 用 pygame 播放提示音（playsound 会调用系统 python，缺 GStreamer 依赖）。
        try:
            if not pygame.mixer.get_init():
                pygame.mixer.init()
        except Exception as e:
            self.get_logger().error(f"Audio output init failed: {e}")

    def _play_prompt(self, name, stop_event=None):
        if stop_event is not None and stop_event.is_set():
            return
        path = self.audio_dict.get(name)
        if not path or not os.path.exists(path):
            self.get_logger().warn(f"Prompt audio missing: {path}")
            return
        try:
            if not pygame.mixer.get_init():
                pygame.mixer.init()
            pygame.mixer.music.load(path)
            pygame.mixer.music.play()
            while pygame.mixer.music.get_busy():
                if stop_event is not None and stop_event.is_set():
                    pygame.mixer.music.stop()
                    break
                time.sleep(0.02)
        except Exception as e:
            self.get_logger().warn(f"Prompt playback failed: {e}")

    def asr_mdoel_init(self):  # 初始化asr模型 / Initialize ASR model
        if self.regional_setting == "international": 
            if self.use_oline_asr:
                self.get_logger().info(f"The online asr model :XUN-FEI ASR is loaded")   
            else:
                self.modelinterface.init_local_asr_model()
                self.get_logger().info(f"The local asr model :XUN-FEI ASR is loaded")
            
        elif self.regional_setting == "China":
            if self.use_oline_asr:
                # -------- SenseVoiceSmall 语音识别  --模型加载----- / Load SenseVoiceSmall online ASR model
                self.get_logger().info(f'The online asr model :{self.modelinterface.init_oline_asr(self.language)} is loaded')
            else:
                self.modelinterface.init_local_asr_model()
                self.get_logger().info('The asr model :SenseVoiceSmall is loaded')
        else:
            while True:
                self.get_logger().info('Please check the regional_setting parameter in yahboom.yaml file, it should be either "China" or "international".')
                time.sleep(1)

    def language_init(self):
        if self.language=='zh':
            self.first_response='longwan-women-1'
            self.error_response='longwan-women-2'        
        elif self.language=='en':
            self.first_response='longxiaochun-women-1'
            self.error_response='longxiaochun-women-2'
        else:
            while True:  
                self.get_logger().error("Language setting error, please check your language setting")
                time.sleep(3)

    def kws_init(self):  # 初始化关键词唤醒相关的内容 / Initialize keyword spotting (KWS) related content
        self.port_name =self.mic_serial_port
        self.audio_request_queue = queue.Queue()  # 用于传递音频请求 / Queue for passing audio requests
        self.serial_port = kws_mic(port=self.port_name, kwsquence=self.audio_request_queue,baudrate=115200)
        self.serial_port.open()
        if not self.serial_port.ser or not self.serial_port.ser.is_open:
            self.get_logger().error("Failed to open KWS serial port.")
        receive_thread = threading.Thread(target=self.serial_port.receive_data)
        receive_thread.daemon = True
        receive_thread.start()                 

    def asr_pub_result(self,asr_result:str)->None:
        msg=String(data=asr_result)
        self.asr_pub.publish(msg)

    def ASR_conversion(self, input_file:str, stop_event=None, worker=None)->str:
        stop_event = stop_event or self.stop_event
        if self.regional_setting == 'China' and self.use_oline_asr:
            output = None
            if worker is not None:
                try:
                    output = worker.recognize(input_file)
                except TimeoutError as exc:
                    self.get_logger().warn(f'Online ASR timed out: {exc}')
                    return 'error'
                except RuntimeError as exc:
                    self.get_logger().warn(
                        f'{exc}; retrying in a fresh worker')
                    output = None
            if output is None:
                if stop_event.is_set():
                    return None
                try:
                    output = run_cancellable(
                        [sys.executable, '-m', 'utils.asr_worker',
                         input_file, self.language],
                        stop_event, self.asr_timeout_s)
                except (TimeoutError, RuntimeError) as exc:
                    self.get_logger().warn(f'Online ASR failed: {exc}')
                    return 'error'
            if output is None:
                return None
            try:
                result = json.loads(output.strip().splitlines()[-1])
            except (ValueError, IndexError) as exc:
                self.get_logger().warn(f'Unreadable ASR worker output: {exc}')
                return 'error'
            if result[0] == 'ok' and len(result) > 1 and result[1]:
                return result[1]
            detail = result[1] if len(result) > 1 else 'unknown error'
            self.get_logger().warn(f'Online ASR failed: {detail}')
            return 'error'
        if self.regional_setting == "international":  
            if self.use_oline_asr:
                res=rec_wav_music_en()
                if res is not None:
                    return res
                else:
                    return "error"
            else:
                result=self.modelinterface.SenseVoiceSmall_ASR(input_file)
                if result[0] == 'ok' and len(result[1]) > 0:
                    return result[1]
                else:
                    self.get_logger().error(f'ASR Error:{result[1]}')  # ASR error.
                    return 'error'
        else:
            if self.use_oline_asr:
                result=self.modelinterface.oline_asr(input_file)
                if result[0] == 'ok' and len(result[1]) > 0:
                    return result[1]
                else:
                    self.get_logger().error(f'ASR Error:{result[1]}')  # ASR error.
                    return 'error'
            else:
                result=self.modelinterface.SenseVoiceSmall_ASR(input_file)
                if result[0] == 'ok' and len(result[1]) > 0:
                    return result[1]
                else:
                    self.get_logger().error(f'ASR Error:{result[1]}')  # ASR error.
                    return 'error'            

    def ready_prompt(self, stop_event):
        if self.wake_reply_audio:
            # Play the spoken reply before arecord opens, so it cannot enter
            # the capture buffer.
            self._play_prompt(self.first_response, stop_event)
            return
        # Short local beep: the user needs to know the wake word was heard.
        # It runs before the caller opens arecord, so the tone can never be
        # fed to VAD; wait for it to finish (plus acoustic tail) first.
        try:
            if not pygame.mixer.get_init():
                pygame.mixer.init()
            config = pygame.mixer.get_init()
            if not config:
                return
            rate, sample_format, channels = config
            if sample_format != -16:
                return
            count = max(1, int(rate * .08))
            samples = array.array('h', (
                int(3000 * math.sin(2*math.pi*1200*i/rate) *
                    math.sin(math.pi*i/count))
                for i in range(count) for _ in range(channels)))
            pygame.mixer.Sound(buffer=samples.tobytes()).play()
            time.sleep(count / rate + .06)
        except Exception as e:
            self.get_logger().warn(f'Prompt playback failed: {e}')

    def listen_for_speech(self, stop_event, audio_path):
        """用系统 arecord 采集 16 kHz 单声道 PCM。

        主机 ai_host 的 PortAudio/ALSA 插件不完整，PyAudio 打开设备会
        失败或段错误；arecord 走系统 ALSA 的 plug 插件，稳定且能直接
        重采样到 16 kHz。
        """
        utterance = UtteranceBuffer(self.frame_duration_ms, self.pre_roll_ms,
                                    self.silence_duration_ms,
                                    self.min_speech_ms,
                                    self.speech_rms_threshold)
        frame_counter = 0  # Frame counter. / 计数器。
        max_frames = max(1, int(self.max_record_seconds * 1000 /
                                self.frame_duration_ms))
        frame_samples = int(self.sample_rate * self.frame_duration_ms / 1000)
        frame_bytes = frame_samples * 2
        device = self.mic_alsa_device or 'plughw:2,0'
        cmd = ['/usr/bin/arecord', '-D', device,
               '-r', str(self.sample_rate), '-f', 'S16_LE',
               '-c', '1', '-t', 'raw', '-q']

        # 清掉 conda 的 ALSA/LD_LIBRARY_PATH，否则 /usr/bin/arecord 会加载
        # ai_host 自带的 libasound，缺少 pulse 插件后无法打开设备。
        env = os.environ.copy()
        for key in ('LD_LIBRARY_PATH', 'ALSA_CONFIG_PATH', 'ALSA_PLUGIN_DIR'):
            env.pop(key, None)

        self.ready_prompt(stop_event)
        if stop_event.is_set():
            return False
        proc = None
        try:
            proc = subprocess.Popen(
                cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=env)
            # select avoids an unbounded stdout.read when a USB mic stalls.
            pending = bytearray()
            deadline = time.monotonic() + self.max_record_seconds + 2.
            prompted = False
            while True:
                if stop_event.is_set():
                    return False
                if time.monotonic() > deadline:
                    raise TimeoutError('microphone capture timed out')
                if not select.select([proc.stdout], [], [], .1)[0]:
                    continue
                chunk = os.read(proc.stdout.fileno(), frame_bytes-len(pending))
                if not chunk:
                    err = ''
                    if proc.poll() is not None:
                        try:
                            err = proc.stderr.read().decode(
                                errors='replace').strip()
                        except Exception:
                            pass
                    self.get_logger().error(
                        f'Microphone capture stopped (device {device}): {err[:300]}')
                    return False
                pending.extend(chunk)
                if len(pending) < frame_bytes:
                    continue
                frame, pending = bytes(pending), bytearray()
                if not prompted:
                    self.get_logger().info('Listening ready')
                    prompted = True
                is_speech = self.vad.is_speech(frame, self.sample_rate)  # VAD detection. / VAD检测。
                if utterance.feed(frame, is_speech):
                    break
                frame_counter += 1
                if frame_counter >= max_frames:
                    self.get_logger().info(
                        f'录音达到 {self.max_record_seconds:g} s 上限，停止')
                    break
        except Exception as e:
            self.get_logger().error(f'Microphone capture failed: {e}')
            return False
        finally:
            if proc is not None and proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=1.0)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait(timeout=1.0)
            if proc is not None:
                proc.stdout.close()
                proc.stderr.close()

        # Save valid recording (remove trailing silence). / 保存有效录音（去除尾部静音）。
        if utterance.speaking and not stop_event.is_set():
            with wave.open(audio_path, 'wb') as wf:
                wf.setnchannels(1)
                wf.setsampwidth(2)
                wf.setframerate(self.sample_rate)
                wf.writeframes(utterance.pcm())
                self.get_logger().info(
                    f'Recording complete: {len(utterance.pcm())/(2*self.sample_rate):.2f}s')
                return True

    def close(self):
        self.stop_event.set()
        self.serial_port.close()
        if self.current_thread:
            self.current_thread.join(timeout=2.)



def main(args=None):
    rclpy.init(args=args)
    sense_voice_node = ASRNode()
    try:
        sense_voice_node.main_loop()
    except KeyboardInterrupt:
        pass
    finally:
        sense_voice_node.close()
        sense_voice_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()


