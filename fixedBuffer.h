#include <cstddef>
#pragma once
template <typename T, size_t Size>
class FixedBuffer {
    private:
        T data[Size] = {};
        size_t head = 0; 
        size_t count = 0;

    public:
        T operator[](size_t i) const {
            if (i >= count) return T(); 
            size_t index;
            if (count < Size) {
                index = i; // Buffer hasn't wrapped yet
            } else {
                index = (head + i) % Size; // head is the oldest element when full
            }
            return data[index];
        }

        
        void push(T value) {
            data[head] = value;
            head = (head + 1) % Size;
            if (count < Size) count++;
        }

        float average() const {
            if (count == 0) return 0;
            float sum = 0;
            for (size_t i = 0; i < count; i++) sum += data[i];
            return sum / count;
        }

        void clear() {
            head = 0;
            count = 0;
        }

        bool empty() const {
            return count == 0;
        }

        T back() const {
            return data[(head - 1 + Size) % Size];
        }

        T front() const {
            return data[head];
        }
        
        size_t size() const { return count; }
};