load_utility '<%= target_name %>/procedures/utilities/morse_code.rb'

# Repeat SOS 3 times with pauses between
3.times do |i|
  puts "--- SOS round #{i + 1} of 3 ---"
  morse_message("SOS")
  wait(2) if i < 2
end

puts "=== SOS Complete ==="
