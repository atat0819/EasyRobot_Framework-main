#pragma once

#include "InputTypes.hpp"
#include "Types.hpp"
#include "FrameworkConfig.hpp"
#include <functional>
#include <unordered_map>
#include <cstdint>
#include <initializer_list>

namespace ER {

using ActionCallback = std::function<void()>;

struct KeyBinding {
    KeyState trigger_state;
    ActionCallback callback;
    const char* action_name;
    bool was_triggered = false;
};

struct ComboKeyBinding {
    uint32_t key_ids[4];
    size_t key_count;
    KeyState trigger_state;
    ActionCallback callback;
    const char* action_name;
    bool was_triggered = false;
};

class InputMapper {
public:
    static constexpr size_t MAX_KEYS = 64;
    static constexpr size_t MAX_BINDINGS = 32;
    static constexpr size_t MAX_COMBO_BINDINGS = 16;

    static InputMapper& instance() {
        static InputMapper inst;
        return inst;
    }

    void bind_key(uint32_t key_id, KeyState trigger_state, ActionCallback callback, const char* action_name = "") {
        if (binding_count_ < MAX_BINDINGS) {
            KeyBinding binding;
            binding.trigger_state = trigger_state;
            binding.callback = callback;
            binding.action_name = action_name;
            
            if (key_bindings_.find(key_id) == key_bindings_.end()) {
                key_bindings_[key_id] = binding;
                binding_count_++;
            } else {
                key_bindings_[key_id] = binding;
            }
        }
    }
    
    void bind_combo_key(std::initializer_list<uint32_t> key_ids, KeyState trigger_state,
                        ActionCallback callback, const char* action_name = "") {
        if (combo_binding_count_ < MAX_COMBO_BINDINGS && key_ids.size() <= 4) {
            ComboKeyBinding binding;
            binding.key_count = key_ids.size();
            binding.trigger_state = trigger_state;
            binding.callback = callback;
            binding.action_name = action_name;
            
            size_t idx = 0;
            for (auto key_id : key_ids) {
                binding.key_ids[idx++] = key_id;
            }
            
            combo_bindings_[combo_binding_count_++] = binding;
        }
    }
    
    void bind_rc_switch(uint8_t switch_id, uint8_t position, KeyState trigger_state, 
                        ActionCallback callback, const char* action_name = "") {
        uint32_t key_code = make_rc_switch_code(switch_id, position);
        bind_key(key_code, trigger_state, callback, action_name);
    }

    void update_from_remote(const RemoteData& remote) {
        update_rc_switch(1, remote.s1);
        update_rc_switch(2, remote.s2);
        
        update_keyboard(remote.keyboard);
        update_mouse(remote.mouse_left, remote.mouse_right);
    }

    void dispatch_all() {
        for (auto& [key_id, binding] : key_bindings_) {
            if (buttons_.find(key_id) != buttons_.end()) {
                KeyState state = buttons_[key_id].get_state();
                if (state == binding.trigger_state) {
                    if (!binding.was_triggered && binding.callback) {
                        binding.callback();
                        binding.was_triggered = true;
                    }
                } else {
                    binding.was_triggered = false;
                }
            }
        }
        
        for (size_t i = 0; i < combo_binding_count_; ++i) {
            auto& binding = combo_bindings_[i];
            bool all_match = true;
            
            for (size_t j = 0; j < binding.key_count; ++j) {
                uint32_t key_id = binding.key_ids[j];
                if (buttons_.find(key_id) == buttons_.end()) {
                    all_match = false;
                    break;
                }
                
                KeyState state = buttons_[key_id].get_state();
                if (state != binding.trigger_state) {
                    all_match = false;
                    break;
                }
            }
            
            if (all_match && !binding.was_triggered && binding.callback) {
                binding.callback();
                binding.was_triggered = true;
            } else if (!all_match) {
                binding.was_triggered = false;
            }
        }
    }
    
    void clear_bindings() {
        key_bindings_.clear();
        buttons_.clear();
        binding_count_ = 0;
        combo_binding_count_ = 0;
    }
    
    size_t get_binding_count() const { return binding_count_; }
    
    KeyState get_key_state(uint32_t key_id) const {
        auto it = buttons_.find(key_id);
        if (it != buttons_.end()) {
            return it->second.get_state();
        }
        return KeyState::IDLE;
    }

private:
    InputMapper() : binding_count_(0), combo_binding_count_(0) {}

    void update_rc_switch(uint8_t switch_id, uint8_t position) {
        for (uint8_t pos = 1; pos <= 3; ++pos) {
            uint32_t key_code = make_rc_switch_code(switch_id, pos);
            bool is_active = (position == pos);
            buttons_[key_code].update(is_active);
        }
    }
    
    void update_keyboard(uint16_t keyboard) {
        update_kb_key(keyboard, 0x0001, KeyCode::KB_W);
        update_kb_key(keyboard, 0x0002, KeyCode::KB_S);
        update_kb_key(keyboard, 0x0004, KeyCode::KB_A);
        update_kb_key(keyboard, 0x0008, KeyCode::KB_D);
        update_kb_key(keyboard, 0x0010, KeyCode::KB_Q);
        update_kb_key(keyboard, 0x0020, KeyCode::KB_E);
        update_kb_key(keyboard, 0x0040, KeyCode::KB_SHIFT);
        update_kb_key(keyboard, 0x0080, KeyCode::KB_CTRL);
        update_kb_key(keyboard, 0x0100, KeyCode::KB_R);
        update_kb_key(keyboard, 0x0200, KeyCode::KB_F);
        update_kb_key(keyboard, 0x0400, KeyCode::KB_G);
        update_kb_key(keyboard, 0x0800, KeyCode::KB_Z);
        update_kb_key(keyboard, 0x1000, KeyCode::KB_X);
        update_kb_key(keyboard, 0x2000, KeyCode::KB_C);
        update_kb_key(keyboard, 0x4000, KeyCode::KB_V);
        update_kb_key(keyboard, 0x8000, KeyCode::KB_B);
    }
    
    void update_kb_key(uint16_t keyboard, uint16_t mask, uint32_t key_code) {
        bool is_pressed = (keyboard & mask) != 0;
        buttons_[key_code].update(is_pressed);
    }
    
    void update_mouse(uint8_t mouse_left, uint8_t mouse_right) {
        buttons_[KeyCode::MOUSE_LEFT].update(mouse_left != 0);
        buttons_[KeyCode::MOUSE_RIGHT].update(mouse_right != 0);
    }

    std::unordered_map<uint32_t, KeyBinding> key_bindings_;
    std::unordered_map<uint32_t, VirtualButton> buttons_;
    size_t binding_count_;
    
    ComboKeyBinding combo_bindings_[MAX_COMBO_BINDINGS];
    size_t combo_binding_count_;
};

inline void bind_key_action(uint32_t key_id, KeyState trigger_state, 
                            ActionCallback callback, const char* action_name = "") {
    InputMapper::instance().bind_key(key_id, trigger_state, callback, action_name);
}

inline void bind_rc_action(uint8_t switch_id, uint8_t position, KeyState trigger_state,
                           ActionCallback callback, const char* action_name = "") {
    InputMapper::instance().bind_rc_switch(switch_id, position, trigger_state, callback, action_name);
}

}
