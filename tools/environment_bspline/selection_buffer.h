#pragma once

#include <array>
#include <stdexcept>
#include <utility>
#include <vector>

namespace microi_mpc::experiment
{
    // Nearest-three insertion needs one temporary fourth entry before trimming.
    // The vector path remains available for paired allocation measurements.
    class SelectionBuffer
    {
       public:
        using Value = std::pair<double,std::size_t>;
        explicit SelectionBuffer(bool fixed) : fixed_(fixed) {}
        std::size_t size() const { return fixed_ ? size_ : dynamic_.size(); }
        bool empty() const { return size() == 0; }
        Value* begin() { return fixed_ || dynamic_.empty() ? storage_.data() : dynamic_.data(); }
        const Value* begin() const { return fixed_ || dynamic_.empty() ? storage_.data() : dynamic_.data(); }
        Value* end() { return size() ? begin()+size() : begin(); }
        const Value* end() const { return size() ? begin()+size() : begin(); }
        Value& front() { return *begin(); }
        Value& back() { return begin()[size()-1]; }
        void emplace_back(double distance,std::size_t index)
        {
            if (!fixed_) { dynamic_.emplace_back(distance,index); return; }
            if (size_ == storage_.size()) throw std::logic_error("nearest-three storage overflow");
            storage_[size_++] = {distance,index};
        }
        void push_back(const Value& value) { emplace_back(value.first,value.second); }
        void pop_back() { if (fixed_) --size_; else dynamic_.pop_back(); }
        void swap(SelectionBuffer& other)
        {
            if (fixed_ != other.fixed_) throw std::logic_error("mixed selection storage modes");
            if (fixed_) { storage_.swap(other.storage_); std::swap(size_,other.size_); }
            else dynamic_.swap(other.dynamic_);
        }

       private:
        bool fixed_;
        std::size_t size_ = 0;
        std::array<Value,4> storage_{};
        std::vector<Value> dynamic_;
    };
}
