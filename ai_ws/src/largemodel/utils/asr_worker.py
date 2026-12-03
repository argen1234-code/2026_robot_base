"""One online ASR call, or a warm server reused across wake sessions.

One-shot mode is the fallback; the parent normally starts ``--server`` as soon
as the wake word fires so the SDK import overlaps the user speaking.
"""
import json
import os
import sys


def _setup():
    # Load only the speech SDK. Importing the complete model interface would
    # initialize OpenCV/OpenAI dependencies on every short command.
    import dashscope
    import yaml
    from pathlib import Path
    from ament_index_python.packages import get_package_share_directory
    config = yaml.safe_load((Path(get_package_share_directory('largemodel'))/
        'config/large_model_interface.yaml').read_text())
    dashscope.api_key = os.environ.get('TONGYI_API_KEY') or config.get('tongyi_api_key')
    if os.environ.get('DASHSCOPE_BASE_URL'):
        dashscope.base_http_api_url = os.environ['DASHSCOPE_BASE_URL']
    if os.environ.get('DASHSCOPE_WS_URL'):
        dashscope.base_websocket_api_url = os.environ['DASHSCOPE_WS_URL']
    return dashscope, config


def _recognise(path, language, dashscope, config):
    from dashscope.audio.asr import Recognition, TranslationRecognizerRealtime
    model = config.get('oline_asr_model')
    sample_rate = config.get('oline_asr_sample_rate')
    if model.startswith('paraformer-'):
        recognition = Recognition(model=model, format='wav',
            sample_rate=sample_rate, callback=None)
        response = recognition.call(path)
        if response.status_code != 200:
            detail = str(getattr(response, 'message', '') or '').strip()
            return ['error', f'HTTP {response.status_code}: {detail}'[:300]]
        sentences = response.get_sentence() or []
        text = ''.join(item.get('text', '') for item in sentences)
        return ['ok', text] if text else ['error', 'empty transcript']
    if model.startswith('gummy-'):
        recognition = TranslationRecognizerRealtime(model=model, format='wav',
            sample_rate=sample_rate, translation_target_languages=[language],
            translation_enabled=True, callback=None)
        response = recognition.call(path)
        text = ''.join(item.text for item in response.transcription_result_list or [])
        if response.error_message:
            return ['error', str(response.error_message)[:300]]
        return ['ok', text] if text else ['error', 'empty transcript']
    return ['error', 'Unsupported online ASR model']


def _serve(language):
    dashscope, config = _setup()
    # stdout is the protocol channel: one RESULT line per request.
    print('READY', flush=True)
    for line in sys.stdin:
        path = line.strip()
        if not path:
            continue
        try:
            result = _recognise(path, language, dashscope, config)
        except Exception as exc:
            # Credentials and request payloads never belong in diagnostics.
            result = ['error', type(exc).__name__]
        print('RESULT ' + json.dumps(result, ensure_ascii=False), flush=True)


def main():
    if len(sys.argv) > 1 and sys.argv[1] == '--server':
        _serve(sys.argv[2] if len(sys.argv) > 2 else 'zh')
        return
    try:
        dashscope, config = _setup()
        result = _recognise(sys.argv[1],
                            sys.argv[2] if len(sys.argv) > 2 else 'zh',
                            dashscope, config)
        print(json.dumps(result, ensure_ascii=False), flush=True)
    except Exception as exc:
        # Credentials and request payloads never belong in diagnostics.
        print(json.dumps(['error', type(exc).__name__]), flush=True)


if __name__ == '__main__':
    main()
