using UnityEngine;
using UnityEngine.InputSystem; // Added New Input System Namespace

public class BearController : MonoBehaviour
{
    [Header("Movement Settings")]
    public float walkSpeed = 2.0f;
    public float runSpeed = 5.0f;
    public float rotationSpeed = 100.0f;

    private Animator animator;

    void Start()
    {
        animator = GetComponent<Animator>();
    }

    void Update()
    {
        // Check if keyboard is connected
        if (Keyboard.current == null) return;

        // 1. Get Forward / Backward Input (W / S or Up / Down)
        float verticalInput = 0f;
        if (Keyboard.current.wKey.isPressed || Keyboard.current.upArrowKey.isPressed)
            verticalInput += 1f;
        if (Keyboard.current.sKey.isPressed || Keyboard.current.downArrowKey.isPressed)
            verticalInput -= 1f;

        // 2. Get Rotation Input (A / D or Left / Right)
        float horizontalInput = 0f;
        if (Keyboard.current.dKey.isPressed || Keyboard.current.rightArrowKey.isPressed)
            horizontalInput += 1f;
        if (Keyboard.current.aKey.isPressed || Keyboard.current.leftArrowKey.isPressed)
            horizontalInput -= 1f;

        // 3. Check if Left Shift is held down
        bool isRunning = Keyboard.current.leftShiftKey.isPressed;

        // 4. Calculate Speed
        float currentSpeed = isRunning ? runSpeed : walkSpeed;

        // Move Forward / Backward
        Vector3 moveDirection = transform.forward * verticalInput * currentSpeed * Time.deltaTime;
        transform.position += moveDirection;

        // Rotate Left / Right
        transform.Rotate(Vector3.up * horizontalInput * rotationSpeed * Time.deltaTime);

        // 5. Update Animator Parameters
        float signedSpeed = verticalInput * (isRunning ? 2.0f : 1.0f);

        animator.SetFloat("Speed", signedSpeed);
        animator.SetBool("isRunning", isRunning && Mathf.Abs(verticalInput) > 0.1f);
    }
}