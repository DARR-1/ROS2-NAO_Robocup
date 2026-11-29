#define DSL_OPEN_STATE(id, init_flag) \
  class id##_state : public State { \
  public: \
    explicit id##_state(Self & o) : State(o, #id, init_flag), self(o) {} \
    Self & self;

#define state(id)         DSL_OPEN_STATE(id, false)
#define initial_state(id) DSL_OPEN_STATE(id, true)

#define end_state(id) \
  }; \
  id##_state id##_{*this};

#define action        void action() override
#define transition    std::string transition() override

#define goto(id) return #id
#define stay           return name