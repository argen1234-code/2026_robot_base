"""Explicit visual commands, including the truncated forms observed on the Pi."""
import re

VISUAL_HINT = re.compile(r'跟随|跟着我|跟我走|靠近模式|靠近一次')
NEGATED = re.compile(r'不要|不用|别|不想|不能|取消|不(?:要)?(?:开启|打开|启动|跟随|靠近)')
PREFIX = r'(?:(?:你好小亚|小亚你好|你好小鑫|小鑫你好|你好小雅|小亚|小鑫|小雅|请你|请|麻烦你|你|帮我|我想|我要|好的|现在|马上))*'
SUFFIX = r'(?:吧|一下|谢谢)?'
FOLLOW = re.compile(PREFIX + r'(?:开启跟随模式|打开跟随模式|启动跟随模式|启跟随模式|跟随模式|开始跟随|跟随我|跟着我|跟我走)' + SUFFIX)
APPROACH = re.compile(PREFIX + r'(?:开启靠近模式|打开靠近模式|启动靠近模式|启靠近模式|靠近模式|靠近一次)' + SUFFIX)


def visual_command(text):
    cleaned = re.sub(r'[\s，。！？、,.!?：:；;]', '', text or '')
    if NEGATED.search(cleaned):
        return None
    if FOLLOW.fullmatch(cleaned):
        return 'visual-follow'
    if APPROACH.fullmatch(cleaned):
        return 'visual-approach'
    return None
