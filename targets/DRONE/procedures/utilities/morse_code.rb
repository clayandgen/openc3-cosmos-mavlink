# ---------------------------------------------------------------------------
# Morse code flashlight library
#
# Uses the flashlight payload helpers to blink morse code messages.
# Timing is based on the standard: 1 unit = dot, 3 units = dash,
# 1 unit gap between parts of the same letter, 3 units between letters,
# 7 units between words.
# ---------------------------------------------------------------------------

load_utility '<%= target_name %>/procedures/utilities/flashlight_payload.rb'

MORSE_DOT_MS        = 200   # dot duration (ms)
MORSE_DASH_MS       = 600   # dash duration (ms)
MORSE_SYMBOL_GAP_MS = 300   # gap between symbols within a letter (ms)
MORSE_LETTER_GAP_MS = 600   # gap between letters (ms)
MORSE_WORD_GAP_MS   = 600   # gap between words (ms)

MORSE_TABLE = {
  'A' => '.-',    'B' => '-...',  'C' => '-.-.',  'D' => '-..',
  'E' => '.',     'F' => '..-.',  'G' => '--.',   'H' => '....',
  'I' => '..',    'J' => '.---',  'K' => '-.-',   'L' => '.-..',
  'M' => '--',    'N' => '-.',    'O' => '---',   'P' => '.--.',
  'Q' => '--.-',  'R' => '.-.',   'S' => '...',   'T' => '-',
  'U' => '..-',   'V' => '...-',  'W' => '.--',   'X' => '-..-',
  'Y' => '-.--',  'Z' => '--..',
  '0' => '-----', '1' => '.----', '2' => '..---', '3' => '...--',
  '4' => '....-', '5' => '.....', '6' => '-....', '7' => '--...',
  '8' => '---..', '9' => '----.',
}

def morse_dot
  flashlight_on
  wait(MORSE_DOT_MS / 1000.0)
  flashlight_off
end

def morse_dash
  flashlight_on
  wait(MORSE_DASH_MS / 1000.0)
  flashlight_off
end

def morse_letter(char)
  code = MORSE_TABLE[char.upcase]
  return unless code

  puts "  #{char.upcase} => #{code}"
  code.each_char.with_index do |symbol, i|
    wait(MORSE_SYMBOL_GAP_MS / 1000.0) if i > 0
    if symbol == '.'
      morse_dot
    else
      morse_dash
    end
  end
end

def morse_message(text)
  puts "=== Morse: #{text} ==="
  flashlight_deploy
  wait(0.5)

  text.each_char.with_index do |char, i|
    if char == ' '
      wait(MORSE_WORD_GAP_MS / 1000.0)
    else
      wait(MORSE_LETTER_GAP_MS / 1000.0) if i > 0 && text[i - 1] != ' '
      morse_letter(char)
    end
  end

  wait(0.5)
  flashlight_stow
  puts "=== Morse Complete ==="
end
