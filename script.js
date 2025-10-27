// =====================================================================
// 1. CONSTANTES DEL ROBOT Y AMBIENTE
// =====================================================================
const L1 = 12; // Longitud del primer eslabón [cm]
const L2 = 12; // Longitud del segundo eslabón [cm]
const L_PINZA = 2; // Longitud de la pinza (herramienta) [cm]
const L_TCP = L2 + L_PINZA; // Longitud efectiva del eslabón 2 hasta el TCP: 14 cm
const R_MAX = L1 + L_TCP; // Radio máximo del espacio de trabajo: 26 cm

const TI = 0; // Tiempo inicial [s]
const TF = 20; // Tiempo final [s]
const DT = 0.1; // Intervalo de tiempo para discretizar la trayectoria

// Posición inicial de referencia
const XI_REF = 14; // 14 cm
const YI_REF = 14; // 14 cm

// Variables de estado del robot
let current_q1; // Ángulo q1 actual (rad)
let current_q2; // Ángulo q2 actual (rad)
let current_x;  // Posición X actual (cm)
let current_y;  // Posición Y actual (cm)

// =====================================================================
// 2. UTILIDADES MATEMÁTICAS
// =====================================================================
function radToDeg(rad) {
    return rad * (180 / Math.PI);
}

function degToRad(deg) {
    return deg * (Math.PI / 180);
}

/**
 * Normaliza un ángulo al rango [-pi, pi]
 */
function normalizeAngle(angle_rad) {
    let angle = angle_rad % (2 * Math.PI);
    if (angle > Math.PI) {
        angle -= 2 * Math.PI;
    } else if (angle < -Math.PI) {
        angle += 2 * Math.PI;
    }
    return angle;
}

// =====================================================================
// 3. CINEMÁTICA INVERSA (CI)
// =====================================================================
function inverseKinematics(x, y) {
    const r2 = x * x + y * y;
    const r = Math.sqrt(r2);

    if (r > R_MAX || r < Math.abs(L1 - L_TCP)) {
        return null; // Fuera del espacio de trabajo
    }

    const cos_q2 = (r2 - L1 * L1 - L_TCP * L_TCP) / (2 * L1 * L_TCP);
    const q2_temp = Math.acos(Math.min(1, Math.max(-1, cos_q2)));
    
    // Solución de "codo abajo"
    let q2 = -q2_temp; 

    const beta = Math.atan2(y, x);
    const alpha = Math.atan2(L_TCP * Math.sin(q2_temp), L1 + L_TCP * Math.cos(q2_temp));
    
    let q1 = beta - alpha;

    q1 = normalizeAngle(q1);
    q2 = normalizeAngle(q2);

    return { q1: q1, q2: q2 };
}

// =====================================================================
// 4. GENERACIÓN DE TRAYECTORIAS (POLINOMIOS DE QUINTO ORDEN)
// =====================================================================
function getQuinticCoefficients(Pi, Pf) {
    const T = TF - TI;
    const T3 = T * T * T;
    const T4 = T3 * T;
    const T5 = T4 * T;
    
    const a0 = Pi;
    const a1 = 0;
    const a2 = 0;

    const deltaP = Pf - Pi;

    const a3 = 10 * deltaP / T3;
    const a4 = -15 * deltaP / T4;
    const a5 = 6 * deltaP / T5;

    return [a0, a1, a2, a3, a4, a5];
}

function evaluateQuintic(t, coefs) {
    const t2 = t * t;
    const t3 = t2 * t;
    const t4 = t3 * t;
    const t5 = t4 * t;

    return coefs[0] + coefs[1] * t + coefs[2] * t2 + coefs[3] * t3 + coefs[4] * t4 + coefs[5] * t5;
}


// =====================================================================
// 5. CONTROLADOR DE VISTA (CANVAS Y GRÁFICAS)
// =====================================================================

const canvas = document.getElementById('robotCanvas');
const ctx = canvas.getContext('2d');
const centerX = canvas.width / 2;
const centerY = canvas.height / 2;
const scale = 10; // 10 píxeles por cm

let q1Chart, q2Chart; // Instancias de Chart.js

/**
 * Limpia todo el canvas.
 */
function clearCanvas() {
    ctx.clearRect(0, 0, canvas.width, canvas.height);
}

/**
 * Dibuja el robot en el canvas.
 */
function drawRobot(q1, q2) {
    // 1. Calcular cinemática directa (posición del codo y TCP)
    const x1 = L1 * Math.cos(q1);
    const y1 = L1 * Math.sin(q1);
    const x_tcp = x1 + L_TCP * Math.cos(q1 + q2);
    const y_tcp = y1 + L_TCP * Math.sin(q1 + q2);
    
    // 2. Coordenadas en píxeles
    const p0 = { x: centerX, y: centerY };
    const p1 = { x: centerX + x1 * scale, y: centerY - y1 * scale };
    const p_tcp = { x: centerX + x_tcp * scale, y: centerY - y_tcp * scale };

    // 3. Dibujar Espacio de Trabajo
    ctx.beginPath();
    ctx.arc(centerX, centerY, R_MAX * scale, 0, 2 * Math.PI);
    ctx.strokeStyle = '#95a5a6';
    ctx.lineWidth = 1;
    ctx.stroke();

    // 4. Dibujar Sistema de Coordenadas
    ctx.strokeStyle = '#7f8c8d';
    ctx.lineWidth = 0.5;
    ctx.beginPath();
    ctx.moveTo(0, centerY); ctx.lineTo(canvas.width, centerY); // Eje X
    ctx.moveTo(centerX, 0); ctx.lineTo(centerX, canvas.height); // Eje Y
    ctx.stroke();
    
    // Etiquetar ejes
    ctx.fillStyle = '#2c3e50';
    ctx.font = '12px Arial';
    ctx.fillText('X [cm]', canvas.width - 40, centerY + 15);
    ctx.fillText('Y [cm]', centerX + 10, 15);
    ctx.fillText('0', centerX + 5, centerY + 15);

    // 5. DIBUJAR ESLABÓN 1 (L1) - VERDE
    ctx.strokeStyle = '#27ae60';
    ctx.lineWidth = 10;
    ctx.beginPath();
    ctx.moveTo(p0.x, p0.y);
    ctx.lineTo(p1.x, p1.y);
    ctx.stroke();
    
    // 6. DIBUJAR ESLABÓN 2 + PINZA (L_TCP) - AMARILLO/NARANJA
    ctx.strokeStyle = '#f39c12';
    ctx.lineWidth = 10;
    ctx.beginPath();
    ctx.moveTo(p1.x, p1.y);
    ctx.lineTo(p_tcp.x, p_tcp.y);
    ctx.stroke();

    // 7. DIBUJAR ARTICULACIONES (PUNTOS NEGROS RELLENOS)
    ctx.fillStyle = '#000';
    
    // Articulación 1 (Origen)
    ctx.beginPath();
    ctx.arc(p0.x, p0.y, 5, 0, 2 * Math.PI);
    ctx.fill();

    // Articulación 2 (Codo)
    ctx.beginPath();
    ctx.arc(p1.x, p1.y, 5, 0, 2 * Math.PI);
    ctx.fill();

    // Articulación 3 (TCP)
    ctx.beginPath();
    ctx.arc(p_tcp.x, p_tcp.y, 5, 0, 2 * Math.PI);
    ctx.fill();
    
    // Etiquetar posición del TCP
    ctx.fillStyle = '#000';
    ctx.font = '14px Arial';
    ctx.fillText(`(${x_tcp.toFixed(1)}, ${y_tcp.toFixed(1)})`, p_tcp.x + 10, p_tcp.y - 10);
    
    // Actualizar variables de estado global
    current_x = x_tcp;
    current_y = y_tcp;
    current_q1 = q1;
    current_q2 = q2;
}

/**
 * Dibuja la trayectoria cartesiana deseada (línea punteada).
 */
function drawPath(path) {
    if (path.length === 0) return;

    ctx.strokeStyle = '#c0392b'; 
    ctx.lineWidth = 1.5;
    ctx.setLineDash([5, 5]); // Línea punteada
    
    ctx.beginPath();
    
    let startX = centerX + path[0].x * scale;
    let startY = centerY - path[0].y * scale;
    ctx.moveTo(startX, startY);

    for (let i = 1; i < path.length; i++) {
        let nextX = centerX + path[i].x * scale;
        let nextY = centerY - path[i].y * scale;
        ctx.lineTo(nextX, nextY);
    }
    
    ctx.stroke();
    ctx.setLineDash([]); // Restablecer la línea sólida
}

function initCharts() {
    const commonConfig = {
        type: 'line',
        options: {
            scales: {
                x: { title: { display: true, text: 'Tiempo (s)' } },
                y: { title: { display: true, text: 'Ángulo (grados)' } }
            }
        }
    };

    q1Chart = new Chart(document.getElementById('q1Chart'), {
        ...commonConfig,
        data: {
            labels: [],
            datasets: [{ label: 'q1d(t) [deg]', data: [], borderColor: 'rgb(75, 192, 192)', tension: 0.1 }]
        }
    });

    q2Chart = new Chart(document.getElementById('q2Chart'), {
        ...commonConfig,
        data: {
            labels: [],
            datasets: [{ label: 'q2d(t) [deg]', data: [], borderColor: 'rgb(255, 99, 132)', tension: 0.1 }]
        }
    });
}

function updateCharts(trajectory) {
    q1Chart.data.labels = trajectory.time;
    q1Chart.data.datasets[0].data = trajectory.q1d.map(radToDeg);
    q1Chart.update();

    q2Chart.data.labels = trajectory.time;
    q2Chart.data.datasets[0].data = trajectory.q2d.map(radToDeg);
    q2Chart.update();
}

/**
 * Muestra un mensaje de advertencia o información.
 */
function displayMessage(message, type) {
    const msgBox = document.getElementById('workspace-message');
    msgBox.textContent = message;
    msgBox.className = `message-box ${type}`;
    msgBox.style.display = 'block';
}

// =====================================================================
// 6. LÓGICA PRINCIPAL DE TRAYECTORIAS CON ANIMACIÓN FLUIDA
// =====================================================================

/**
 * Genera la trayectoria completa y actualiza la visualización con animación.
 */
function generateAndDrawTrajectory(xf, yf, xi, yi) {
    
    // 1. Verificar CI del PUNTO DE INICIO (xi, yi)
    const initial_q = inverseKinematics(xi, yi);
    if (!initial_q) {
        displayMessage(`ERROR: El punto de inicio actual (${xi.toFixed(1)}, ${yi.toFixed(1)}) tiene Cinemática Inversa inválida. Abortando la trayectoria.`, 'warning');
        return;
    }
    
    // 2. Verificar CI del PUNTO FINAL (xf, yf)
    const desired_qf = inverseKinematics(xf, yf);
    
    if (!desired_qf) {
        const outOfWorkspaceMessage = `ADVERTENCIA: El punto deseado (${xf.toFixed(1)}, ${yf.toFixed(1)}) está fuera del espacio de trabajo (Rmax=${R_MAX} cm). No se generó la trayectoria.`;
        displayMessage(outOfWorkspaceMessage, 'warning');

        // Lógica de Sobreescritura para Posición Inicial (14, 14 cm)
        if (xf === XI_REF && yf === YI_REF) {
            const home_q = inverseKinematics(XI_REF, YI_REF);
            if (home_q) {
                clearCanvas();
                drawRobot(home_q.q1, home_q.q2);
                drawPath([]); // Limpiar cualquier trayectoria previa
                
                current_x = XI_REF;
                current_y = YI_REF;
                current_q1 = home_q.q1;
                current_q2 = home_q.q2;

                displayMessage(`El robot ha sido forzado a mostrarse en su posición inicial (14, 14).`, 'info');
            }
        }
        return; 
    }
    
    // 3. Generar coeficientes para las trayectorias cartesianas
    displayMessage(`Trayectoria generada de (${xi.toFixed(1)}, ${yi.toFixed(1)}) a (${xf.toFixed(1)}, ${yf.toFixed(1)}).`, 'info');

    const coefs_x = getQuinticCoefficients(xi, xf);
    const coefs_y = getQuinticCoefficients(yi, yf);

    // 4. Discretizar y generar la trayectoria
    const trajectory = { time: [], q1d: [], q2d: [], path_xy: [] };

    for (let t = TI; t <= TF; t += DT) {
        const x_t = evaluateQuintic(t, coefs_x);
        const y_t = evaluateQuintic(t, coefs_y);
        
        // Aplicar Cinemática Inversa en cada punto
        const q_t = inverseKinematics(x_t, y_t);
        
        if (!q_t) {
             console.error(`Trayectoria interrumpida en t=${t}s: Punto intermedio (${x_t.toFixed(1)}, ${y_t.toFixed(1)}) fuera de límites.`);
             displayMessage(`ERROR: Trayectoria interrumpida en t=${t.toFixed(1)}s (Paso por singularidad o fuera de alcance).`, 'warning');
             return; 
        }

        trajectory.time.push(t.toFixed(1));
        trajectory.q1d.push(q_t.q1);
        trajectory.q2d.push(q_t.q2);
        trajectory.path_xy.push({x: x_t, y: y_t});
    }

    // 5. Actualizar las gráficas
    updateCharts(trajectory);

    // 6. Configurar la Animación
    
    clearCanvas(); // Limpiamos el canvas antes de la animación
    drawRobot(current_q1, current_q2); // Dibuja el robot en su posición de inicio.
    
    let startTime;
    const pathLength = trajectory.q1d.length;

    function animateMovement(timestamp) {
        if (!startTime) startTime = timestamp;
        
        const elapsed = timestamp - startTime;
        const totalDurationMs = 2000; // Duración de la animación en pantalla (2 segundos)
        const animationProgress = elapsed / totalDurationMs;
        
        if (animationProgress < 1) {
            // Animación en curso: SOLO DIBUJA EL ROBOT
            const index = Math.min(pathLength - 1, Math.floor(animationProgress * pathLength));
            
            const q1_t = trajectory.q1d[index];
            const q2_t = trajectory.q2d[index];

            clearCanvas(); // Limpiamos el canvas en cada frame
            drawRobot(q1_t, q2_t); 
            
            requestAnimationFrame(animateMovement);
        } else {
            // Animación terminada: DIBUJA EL ROBOT FINAL Y LA TRAYECTORIA
            const final_q1 = trajectory.q1d[pathLength - 1];
            const final_q2 = trajectory.q2d[pathLength - 1];
            
            clearCanvas(); 
            drawRobot(final_q1, final_q2);
            drawPath(trajectory.path_xy); // Se dibuja la trayectoria punteada solo al finalizar
            
            // Actualiza la posición inicial para el siguiente movimiento.
            current_q1 = final_q1;
            current_q2 = final_q2;
        }
    }

    // Inicia la animación
    requestAnimationFrame(animateMovement);
}

// =====================================================================
// 7. INICIALIZACIÓN
// =====================================================================

function init() {
    initCharts();

    // 1. Calcular la posición inicial (14, 14)
    const q_initial = inverseKinematics(XI_REF, YI_REF);
    
    if (q_initial) {
        current_q1 = q_initial.q1;
        current_q2 = q_initial.q2;
        current_x = XI_REF;
        current_y = YI_REF;
    } else {
        // Fallback (solo si CI falla para el punto inicial, lo cual es muy improbable)
        current_q1 = degToRad(0);
        current_q2 = degToRad(0);
    }

    // 2. Dibujar el robot en la posición inicial
    clearCanvas();
    drawRobot(current_q1, current_q2);
    
    // 3. Configurar eventos de botones
    document.getElementById('move-tcp-btn').addEventListener('click', () => {
        const xd = parseFloat(document.getElementById('xd').value);
        const yd = parseFloat(document.getElementById('yd').value);
        
        // Usamos la posición actual como punto de inicio (current_x, current_y)
        generateAndDrawTrajectory(xd, yd, current_x, current_y);
    });

    document.getElementById('home-position-btn').addEventListener('click', () => {
        // Usamos la posición actual como punto de inicio
        generateAndDrawTrajectory(XI_REF, YI_REF, current_x, current_y);
    });
}

// Iniciar la aplicación
window.onload = init;