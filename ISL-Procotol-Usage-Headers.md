The 3 header files that implement the protocol usage are included here.  But first, a sample use code:

    ISLProtocol p(64); // Intend to use 64 byte telemetry
    ISLProtocol::Requests reqs(64); // must match previous line buffer size
    ISLProtocol::Buffer cmd_buffer(64); // this one is always 64
    reqs.set_request(0,ISLProtocol::REQ_PITCH);
    reqs.set_request(0,ISLProtocol::REQ_ROLL);
    reqs.set_request(0,ISLProtocol::REQ_YAW);
    cmd_buffer.set_payload(reqs);
    write_to_serial_port(cmd_buffer.get(),64);
    ISLProtocol::TelemetryFields tf;
    while (!done)
    {
      uint8_t buffer[MY_BUFFER_SIZE]; // This size is unimportant, any will do (not too big)
      int actual_bytes_read = read_from_serial_port(buffer);
      p.add_data(buffer,actual_bytes_read);
      if (p.copy_telemetry(tf,reqs))
      {
        // do something with telemetry received
      }
      ISLProtocol::ChannelsOverride rc;
      rc.set_chan(2,1500); // Set throttle to mid-range value
      cmd_buffer.set_payload(rc);
      write_to_serial_port(cmd_buffer.get(),64);
    }



= isl_prot3.h =

    #ifndef isl_prot3_h__
    #define isl_prot3_h__

    #include <threads.h>
    #include <cyclic.h>
    #include <cstdint>
    #include <algorithm>

    inline uint16_t crc16(uint16_t crc, uint8_t b)
    {
      crc ^= b;
      for (int i = 0; i < 8; ++i)
      {
        if (crc & 1)
          crc = (crc >> 1) ^ 0xA001;
        else
          crc = (crc >> 1);
      }
      return crc;
    }


    class ISLProtocol
    {
    public:
      static const uint32_t SYNC_FLAG = 0xFEEDBEEF;
      static const uint32_t CMD_RC = 0x00000001;
      static const uint32_t CMD_CFG = 0x00000002;

      static const unsigned REQUEST_LIMIT = 32;

      static const uint32_t SYNC_FLAG_SIZE = sizeof(SYNC_FLAG);
      static const uint32_t CMD_SIZE = sizeof(CMD_RC);
      static const uint32_t CRC_SIZE = sizeof(uint16_t);

      static const uint8_t REQ_NONE = 0x00;
      static const uint8_t REQ_PITCH = 0x01;
      static const uint8_t REQ_ROLL = 0x02;
      static const uint8_t REQ_YAW = 0x03;
      static const uint8_t REQ_ALT = 0x04;
      static const uint8_t REQ_RC1 = 0x05;
      static const uint8_t REQ_RC2 = 0x06;
      static const uint8_t REQ_RC3 = 0x07;
      static const uint8_t REQ_RC4 = 0x08;
      static const uint8_t REQ_RC5 = 0x09;
      static const uint8_t REQ_RC6 = 0x0a;
      static const uint8_t REQ_RC7 = 0x0b;
      static const uint8_t REQ_RC8 = 0x0c;
      static const uint8_t REQ_GPS_LNG = 0x0d;
      static const uint8_t REQ_GPS_LAT = 0x0e;
      static const uint8_t REQ_GPS_ALT = 0x0f;
      static const uint8_t REQ_OPT_VX = 0x10;
      static const uint8_t REQ_OPT_VY = 0x11;
      static const uint8_t REQ_OPT_LAST = 0x12;
      static const uint8_t REQ_OPT_H  = 0x13;

      class Buffer
      {
      public:
        uint8_t* get() { return &m_Buffer[0]; }
        const uint8_t* get() const { return &m_Buffer[0]; }
        uint8_t* get_data() { return get() + SYNC_FLAG_SIZE; }
        const uint8_t* get_data() const { return get() + SYNC_FLAG_SIZE; }


        Buffer(unsigned size)
        : m_BufferSize(size)
        , m_Buffer(size,0)
        {
          *(reinterpret_cast<uint32_t*>(get())) = SYNC_FLAG;
        }

        unsigned size() const { return m_BufferSize; }

        unsigned payload_size() const
        {
          return m_BufferSize - SYNC_FLAG_SIZE - CRC_SIZE;
        }

        template<class T>
        bool set_payload(const T& t)
        {
          if (sizeof(t) > payload_size()) return false;
          const uint8_t* src = reinterpret_cast<const uint8_t*>(&t);
          std::copy_n(src, sizeof(T), get_data());
          set_crc();
          return true;
        }

        uint16_t calc_crc() const
        {
          uint16_t crc = 0xFFFF;
          int n = m_BufferSize - CRC_SIZE;
          for (int i = 0; i < n; ++i)
            crc = crc16(crc, m_Buffer[i]);
          return crc;
        }

        void set_crc() { crc_field() = calc_crc(); }

        bool verify() const
        {
          return crc_field() == calc_crc();
        }
      private:
        uint16_t& crc_field()
        {
          return *(reinterpret_cast<uint16_t*>(get_data() + payload_size()));
        }

        const uint16_t& crc_field() const
        {
          return *(reinterpret_cast<const uint16_t*>(get_data() + payload_size()));
        }

        std::vector<uint8_t> m_Buffer;
        unsigned             m_BufferSize;
      };

      struct ChannelsOverride
      {
        ChannelsOverride() : command(CMD_RC) { std::fill_n(chans, 8, 0); }
        void set_chan(int ch, uint16_t value)
        {
          if (ch >= 0 && ch < 8) chans[ch] = value;
        }
      private:
        uint32_t command;
        uint16_t chans[8];
      };

      struct Requests
      {
        Requests(unsigned sz)
        : command(CMD_CFG) 
        , buffer_size(sz)
        {
          uint32_t r=REQ_NONE;
          std::fill_n(reqs, sizeof(reqs), r); 
        }

        void set_request(int index, uint8_t req)
        {
          if (index >= 0 && index < REQUEST_LIMIT) reqs[index] = req;
        }
        unsigned size() const { return sizeof(reqs); }
        uint8_t  operator()(unsigned index) const  { return reqs[index]; }
      private:
        uint32_t command;
        uint32_t buffer_size;
        uint8_t  reqs[REQUEST_LIMIT];
      };

      struct TelemetryFields
      {
        float pitch, roll, yaw, alt;
        uint16_t rcin[8];
        uint32_t gps_lng, gps_lat, gps_alt;
        float    opt_vx, opt_vy, opt_h;
        uint32_t opt_last;

    #define PARSE_FIELD(type,field) { field=*((type*)ptr); ptr+=sizeof(type); } break

        void parse(const uint8_t* ptr, const Requests& reqs)
        {
          for (unsigned i = 0; i < reqs.size(); ++i)
          {
            uint8_t req = reqs(i);
            switch (req)
            {
            case REQ_NONE: break;
            case REQ_PITCH: PARSE_FIELD(float,pitch);
            case REQ_ROLL: PARSE_FIELD(float, roll);
            case REQ_YAW: PARSE_FIELD(float, yaw);
            case REQ_ALT: PARSE_FIELD(float, alt);
            case REQ_RC1: PARSE_FIELD(uint16_t, rcin[0]);
            case REQ_RC2: PARSE_FIELD(uint16_t, rcin[1]);
            case REQ_RC3: PARSE_FIELD(uint16_t, rcin[2]);
            case REQ_RC4: PARSE_FIELD(uint16_t, rcin[3]);
            case REQ_RC5: PARSE_FIELD(uint16_t, rcin[4]);
            case REQ_RC6: PARSE_FIELD(uint16_t, rcin[5]);
            case REQ_RC7: PARSE_FIELD(uint16_t, rcin[6]);
            case REQ_RC8: PARSE_FIELD(uint16_t, rcin[7]);
            case REQ_GPS_LNG: PARSE_FIELD(uint32_t, gps_lng);
            case REQ_GPS_LAT: PARSE_FIELD(uint32_t, gps_lat);
            case REQ_GPS_ALT: PARSE_FIELD(uint32_t, gps_alt);
            case REQ_OPT_VX: PARSE_FIELD(float, opt_vx);
            case REQ_OPT_VY: PARSE_FIELD(float, opt_vy);
            case REQ_OPT_LAST: PARSE_FIELD(uint32_t, opt_last);
            }
          }
        }

    #undef PARSE_FIELD
      };

    private:
      Mutex           m_Mutex;
      Buffer          m_TelemetryBuffer;
      bool            m_Updated;
      CyclicBuffer<uint8_t> m_InputBuffer;
      uint8_t         m_SyncFlag[4];
      double          m_LostFrames;
      unsigned        m_BufferSize;
    public:
      ISLProtocol(unsigned buffer_size)
        : m_Updated(false)
        , m_InputBuffer(buffer_size*4)
        , m_LostFrames(0)
        , m_BufferSize(buffer_size)
        , m_TelemetryBuffer(buffer_size)
      {
        uint32_t flag=SYNC_FLAG;
        const uint8_t* ptr = reinterpret_cast<const uint8_t*>(&flag);
        std::copy_n(ptr, 4, m_SyncFlag);
      }

      double get_lost_frames() const { return m_LostFrames; }

      bool copy_telemetry(TelemetryFields& t, const Requests& reqs)
      {
        SYNCHRONIZED;
        if (!m_Updated) return false;
        const uint8_t* ptr = m_TelemetryBuffer.get_data();
        t.parse(ptr,reqs);
        m_Updated = false;
        return true;
      }

      void add_data(const uint8_t* buffer, int len)
      {
        SYNCHRONIZED;
        m_InputBuffer.push(buffer, len);
        while (m_InputBuffer.size() >= m_BufferSize)
        {
          if (m_InputBuffer.compare_top(m_SyncFlag, SYNC_FLAG_SIZE))
          {
            m_InputBuffer.top(m_TelemetryBuffer.get(),m_BufferSize);
            if (m_TelemetryBuffer.verify())
            {
              m_Updated = true;
            }
            else
            {
              m_LostFrames += 1.0;
            }
            m_InputBuffer.pop(m_BufferSize);
          }
          else
          {
            m_InputBuffer.pop();
            m_LostFrames += (1.0 / m_BufferSize);
          }
        }
      }
    };

    #endif // isl_prot3_h__


= cyclic.h =

    #ifndef cyclic_h__
    #define cyclic_h__

    template<class T>
    class CyclicBuffer
    {
      typedef T                       value_type;
      typedef std::vector<value_type> buffer_type;

      buffer_type m_Buffer;
      unsigned    m_Begin;
      unsigned    m_End;
      unsigned    m_Capacity;

      void push_no_check(const value_type& v)
      {
        m_Buffer[m_End++] = v;
        if (m_End == m_Capacity) m_End = 0;
      }

      const value_type& at(unsigned index) const
      {
        return m_Buffer[index%capacity()];
      }
    public:
      CyclicBuffer(unsigned capacity) 
      : m_Buffer(capacity)
      , m_Begin(0)
      , m_End(0)
      , m_Capacity(capacity)
      {}

      unsigned capacity() const { return m_Capacity; }
      bool     empty()    const { return m_End == m_Begin; }
      bool     full()     const { return space() == 0; }
      unsigned size()     const { return (m_End >= m_Begin ? (m_End - m_Begin) : (m_End+m_Capacity-m_Begin)); }
      unsigned space()    const { return capacity() - size() - 1; }

      bool     push(const value_type& v)
      {
        if (full()) return false;
        push_no_check(v);
        return true;
      }

      bool push(const value_type* arr, unsigned len)
      {
        if (len > space()) return false;
        for (unsigned i = 0; i < len; ++i)
          push_no_check(arr[i]);
        return true;
      }

      bool top(value_type* arr, unsigned len) const
      {
        if (size() < len) return false;
        for (unsigned i = 0; i < len; ++i)
          arr[i] = m_Buffer[(m_Begin + i) % capacity()];
        return true;
      }

      const value_type& top() const
      {
        return m_Buffer[m_Begin];
      }

      bool pop(unsigned n)
      {
        if (size() < n) return false;
        m_Begin = (m_Begin + n) % capacity();
        return true;
      }

      bool pop()
      {
        if (empty()) return false;
        if (++m_Begin == m_Capacity) m_Begin = 0;
        return true;
      }

      bool compare_top(const value_type* arr, unsigned len) const
      {
        if (size() < len) return false;
        for (unsigned i = 0; i < len; ++i)
          if (at(m_Begin + i) != arr[i]) return false;
        return true;
      }
    };

    #endif // cyclic_h__


= threads.h =

    #ifndef H_THREADS
    #define H_THREADS

    #include <thread>
    #include <mutex>

    typedef std::mutex Mutex;

    class Monitor
    {
      Mutex& m_Mutex;
    public:
      Monitor(Mutex& m) : m_Mutex(m) { m_Mutex.lock(); }
      ~Monitor() { m_Mutex.unlock(); }
    };

    #define MONITOR(x) Monitor l_##__LINE__(x)
    #define SYNCHRONIZED MONITOR(m_Mutex)


    #endif // H_THREADS

